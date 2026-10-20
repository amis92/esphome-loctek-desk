#include "loctek_desk.h"

#include "esphome/core/log.h"

#include <cinttypes>
#include <cmath>
#include <cstring>

namespace esphome {
namespace loctek_desk {

static const char *const TAG = "loctek_desk";

static constexpr uint8_t DIR_RX = 0;
static constexpr uint8_t DIR_TX = 1;
static constexpr uint8_t DIR_SENSE = 2;
static const char *const DIR_NAMES[] = {"RX", "TX", "SENSE"};

static constexpr uint8_t STATE_VERSION = 3;
// How long the box may stay silent before it counts as asleep.
static constexpr uint32_t POLL_TIMEOUT_MS = 300;
// How long to wait for the box to wake after raising PIN 20.
static constexpr uint32_t WAKE_WAIT_MS = 1500;
// Keep PIN 20 up this long after the last key frame (on-demand mode).
static constexpr uint32_t WAKE_HOLD_MS = 15000;
// In poll mode, send anyway when no poll arrived for this long.
static constexpr uint32_t POLL_FALLBACK_MS = 120;
static constexpr uint32_t STATS_INTERVAL_MS = 60000;
// Holds for the handset's long-press procedures, with margin over the manual's figures.
static constexpr uint32_t LIMIT_HOLD_MS = 4000;
// A key sequence waits this long for the desk to stand still.
static constexpr uint32_t SCRIPT_QUEUE_TIMEOUT_MS = 15000;
static constexpr uint16_t PRESET_KEYS[4] = {proto::KEY_P1, proto::KEY_P2, proto::KEY_P3, proto::KEY_P4};

static bool is_reset_display(const std::string &t) {
  return t == "ASr" || t == "rSt" || t == "RSt" || t == "ASt" || t == "RST" || t == "AST";
}

static bool is_error_display(const std::string &t) {
  return t.size() >= 2 && t[0] == 'E' && t[1] >= '0' && t[1] <= '9';
}

// ================================================================ setup

void LoctekDesk::setup() {
  if (this->wake_pin_ != nullptr) {
    this->wake_pin_->setup();
    this->wake_level_ = this->wake_mode_ == WAKE_ALWAYS;
    this->wake_pin_->digital_write(this->wake_level_);
  }
  this->motion_.set_config(this->motion_cfg_);

  this->pref_ = global_preferences->make_preference<SavedState>(fnv1_hash("loctek_desk_state_v3"));
  SavedState s{};
  bool loaded = this->pref_.load(&s) && s.version == STATE_VERSION;
  if (!loaded) {
    // Version 2 had the same layout but learned its coast factors and gains
    // against an older model: keep everything else, learn those again.
    auto old_pref = global_preferences->make_preference<SavedState>(fnv1_hash("loctek_desk_state_v2"));
    if (old_pref.load(&s) && s.version == 2) {
      s.version = STATE_VERSION;
      s.scale_up = s.scale_down = 0;
      s.gain_up = s.gain_down = 0;
      loaded = true;
      ESP_LOGI(TAG, "Migrated saved state from version 2");
    }
  }
  if (loaded) {
    this->saved_ = s;
    if (s.gain_up > 1.0f && s.gain_up < 100.0f && s.gain_down > 1.0f && s.gain_down < 100.0f)
      this->motion_.set_correction_gains(s.gain_up, s.gain_down);
    if (s.height >= this->motion_cfg_.min_height - 5 && s.height <= this->motion_cfg_.max_height + 5)
      this->motion_.restore_height(s.height);
    if (s.scale_up > 0.2f && s.scale_up < 3.0f && s.scale_down > 0.2f && s.scale_down < 3.0f)
      this->motion_.set_scales(s.scale_up, s.scale_down);
    this->motion_.set_limits_suspect(s.limits_suspect);
    for (int i = 0; i < 4; i++)
      this->preset_heights_[i] = s.preset_heights[i];
    this->upper_limit_missing_ = s.upper_limit_missing;
    this->lower_limit_missing_ = s.lower_limit_missing;
    ESP_LOGI(TAG, "Restored: height %.1f, coast %.2f/%.2f, limits %s", s.height, s.scale_up, s.scale_down,
             s.limits_suspect ? "SUSPECT" : "ok");
  }

#ifdef USE_SENSOR
  for (int i = 0; i < 4; i++)
    this->publish_preset_(i);
  if (this->coast_up_sensor_ != nullptr)
    this->coast_up_sensor_->publish_state(this->motion_.scale_up());
  if (this->coast_down_sensor_ != nullptr)
    this->coast_down_sensor_->publish_state(this->motion_.scale_down());
#endif
#ifdef USE_BINARY_SENSOR
  if (this->suspect_sensor_ != nullptr)
    this->suspect_sensor_->publish_initial_state(this->motion_.limits_suspect());
  if (this->duty_sensor_ != nullptr)
    this->duty_sensor_->publish_initial_state(false);
  if (this->moving_sensor_ != nullptr)
    this->moving_sensor_->publish_initial_state(false);
#endif
  this->heat_pref_ = global_preferences->make_preference<HeatSaved>(fnv1_hash("loctek_desk_heat"));
  HeatSaved hs{};
  if (this->heat_pref_.load(&hs) && hs.level >= 0 && hs.level < 2000) {
    this->heat_.restore(hs.level, 0);
    this->heat_saved_level_ = hs.level;
    // Credit the cooling while we were off once the wall clock is known.
    if (hs.epoch > 1600000000u)
      this->heat_restore_epoch_ = hs.epoch;
    ESP_LOGI(TAG, "Restored motor heat %.0f s", hs.level);
  }
  this->stats_since_ = millis();
}

void LoctekDesk::dump_config() {
  ESP_LOGCONFIG(TAG, "LoctekMotion desk:");
  LOG_PIN("  Wake pin (PIN 20): ", this->wake_pin_);
  ESP_LOGCONFIG(TAG, "  Wake mode: %s", this->wake_mode_ == WAKE_ALWAYS ? "always" : "on demand");
  ESP_LOGCONFIG(TAG, "  TX mode: %s, interval %" PRIu32 " ms, %u release frames",
                this->tx_mode_ == TX_ON_POLL ? "answer polls" : "interval", this->tx_interval_,
                this->release_frames_);
  ESP_LOGCONFIG(TAG, "  Sense UART: %s", this->sense_uart_ != nullptr ? "yes" : "no");
  ESP_LOGCONFIG(TAG, "  Height range: %.1f - %.1f cm", this->motion_cfg_.min_height, this->motion_cfg_.max_height);
  ESP_LOGCONFIG(TAG, "  Duty limit: %.0f s of motor heat (2 min on, 18 off); now %.0f s", this->heat_.limit(),
                this->heat_.level());
  ESP_LOGCONFIG(TAG, "  Coast factors: up %.2f, down %.2f", this->motion_.scale_up(), this->motion_.scale_down());
  ESP_LOGCONFIG(TAG, "  Box limits: %s", this->motion_.limits_suspect() ? "SUSPECT" : "trusted");
#ifdef USE_SENSOR
  LOG_SENSOR("  ", "Height", this->height_sensor_);
#endif
#ifdef USE_TEXT_SENSOR
  LOG_TEXT_SENSOR("  ", "Display", this->display_sensor_);
#endif
}

// ================================================================ main loop

void LoctekDesk::loop() {
  uint32_t now = millis();
  this->read_desk_();
  if (this->sense_uart_ != nullptr)
    this->read_sense_();
  now = millis();
  if (this->raw_active_ && !this->sending_)
    this->raw_active_ = false;
  this->service_script_(now);
  this->service_motion_(now);
  this->service_tx_(millis());
  this->update_wake_pin_(millis());
  this->track_duty_(now);
  this->publish_state_(now);
  if (this->save_due_ms_ != 0 && static_cast<int32_t>(now - this->save_due_ms_) >= 0)
    this->save_state_();
  if (now - this->stats_since_ >= STATS_INTERVAL_MS)
    this->log_stats();
}

// ================================================================ receiving

void LoctekDesk::read_desk_() {
  uint8_t byte;
  while (this->available() > 0 && this->read_byte(&byte)) {
    switch (this->parser_.feed(byte)) {
      case proto::FrameParser::FRAME:
        this->handle_frame_(this->parser_);
        break;
      case proto::FrameParser::BAD_CRC:
        this->count_bad_crc_++;
        break;
      case proto::FrameParser::BAD_FRAME:
        this->count_bad_frame_++;
        break;
      default:
        break;
    }
  }
}

void LoctekDesk::handle_frame_(const proto::FrameParser &p) {
  uint32_t now = millis();
  uint8_t type = p.type();
  this->count_type_[type]++;
  this->log_frame_change_(DIR_RX, p.frame(), p.size(), now);
  switch (type) {
    case proto::TYPE_POLL:
      this->last_poll_ms_ = now;
      if (this->sending_ && this->tx_mode_ == TX_ON_POLL)
        this->poll_pending_ = true;
      break;
    case proto::TYPE_DISPLAY:
      if (p.payload_size() >= 3)
        this->handle_display_(p.payload(), now);
      break;
    case proto::TYPE_BEEP:
      this->beeps_++;
      break;
    default:
      break;
  }
}

void LoctekDesk::handle_display_(const uint8_t seg[3], uint32_t now) {
  this->last_display_ms_ = now;
  proto::Display d = proto::decode_display(seg);
  if (d.numeric)
    this->motion_.height_sample(now, d.value);
  if (std::memcmp(seg, this->last_display_raw_, 3) == 0)
    return;
  std::memcpy(this->last_display_raw_, seg, 3);
  if (this->display_text_ == d.text)
    return;
  this->display_text_ = d.text;
  ESP_LOGV(TAG, "Display: '%s' (%02X %02X %02X)", d.text, seg[0], seg[1], seg[2]);
#ifdef USE_TEXT_SENSOR
  if (this->display_sensor_ != nullptr)
    this->display_sensor_->publish_state(this->display_text_);
#endif
  if (d.numeric)
    this->display_error_ = false;  // a blank display (it sleeps) says nothing either way
  if (d.numeric || d.blank)
    return;
  ESP_LOGI(TAG, "Display shows '%s'", d.text);
  if (is_error_display(this->display_text_)) {
    ESP_LOGW(TAG, "Control box error %s", d.text);
    this->display_error_ = true;
  }
  if (is_reset_display(this->display_text_) && !this->motion_.limits_suspect()) {
    // A box that needs a reset may have lost its height limits.
    ESP_LOGW(TAG, "Control box asks for a reset (%s); treating its limits as lost", d.text);
    this->motion_.set_limits_suspect(true);
    this->save_due_ms_ = now + 2000;
  }
}

void LoctekDesk::read_sense_() {
  uint8_t byte;
  while (this->sense_uart_->available() > 0 && this->sense_uart_->read_byte(&byte)) {
    switch (this->sense_parser_.feed(byte)) {
      case proto::FrameParser::FRAME:
        this->handle_sense_frame_(this->sense_parser_);
        break;
      case proto::FrameParser::BAD_CRC:
      case proto::FrameParser::BAD_FRAME:
        this->count_sense_bad_++;
        break;
      default:
        break;
    }
  }
}

void LoctekDesk::handle_sense_frame_(const proto::FrameParser &p) {
  this->count_sense_frames_++;
  bool echo = false;
  if (p.type() == proto::TYPE_KEYS && p.payload_size() >= 2 && this->echo_expected_ > 0) {
    uint16_t keys = p.payload()[0] | (p.payload()[1] << 8);
    if (keys == this->last_sent_keys_) {
      echo = true;
      this->echo_expected_--;
    }
  }
  if (echo) {
    this->count_sense_echo_++;
  } else {
    this->count_sense_foreign_++;
    this->log_frame_change_(DIR_SENSE, p.frame(), p.size(), millis());
  }
}

// ================================================================ sending

void LoctekDesk::sender_hold_(uint16_t keys, uint32_t duration_ms) {
  uint32_t now = millis();
  this->keys_ = keys;
  this->holding_ = true;
  this->hold_until_ = duration_ms == 0 ? 0 : now + duration_ms;
  if (duration_ms != 0 && this->hold_until_ == 0)
    this->hold_until_ = 1;
  this->release_left_ = 0;
  this->last_activity_ms_ = now;
  if (!this->sending_) {
    this->sending_ = true;
    this->poll_pending_ = false;
    this->high_freq_.start();
  }
}

void LoctekDesk::sender_release_() {
  if (!this->sending_ || !this->holding_)
    return;
  this->holding_ = false;
  this->release_left_ = this->release_frames_;
}

void LoctekDesk::service_tx_(uint32_t now) {
  if (!this->sending_)
    return;
  if (this->holding_ && this->hold_until_ != 0 && static_cast<int32_t>(now - this->hold_until_) >= 0) {
    this->holding_ = false;
    this->release_left_ = this->release_frames_;
  }
  if (this->wake_mode_ == WAKE_ON_DEMAND && now - this->last_poll_ms_ > POLL_TIMEOUT_MS &&
      now - this->last_activity_ms_ < WAKE_WAIT_MS)
    return;  // PIN 20 just went up; give the box time to start polling

  bool due;
  if (this->tx_mode_ == TX_ON_POLL) {
    due = this->poll_pending_ || now - this->last_tx_ms_ >= POLL_FALLBACK_MS;
  } else {
    due = now - this->last_tx_ms_ >= this->tx_interval_;
  }
  if (!due)
    return;
  this->poll_pending_ = false;

  if (this->holding_) {
    this->send_keys_now_(this->keys_);
  } else if (this->release_left_ > 0) {
    this->send_keys_now_(proto::KEY_NONE);
    this->release_left_--;
  } else {
    this->sending_ = false;
    this->high_freq_.stop();
  }
}

void LoctekDesk::send_keys_now_(uint16_t keys) {
  uint8_t frame[8];
  size_t n = proto::build_key_frame(keys, frame);
  this->write_array(frame, n);
  uint32_t now = millis();
  this->last_tx_ms_ = now;
  this->last_activity_ms_ = now;
  this->last_sent_keys_ = keys;
  if (this->echo_expected_ < 4)
    this->echo_expected_++;
  this->count_tx_++;
  this->log_frame_change_(DIR_TX, frame, n, now);
}

void LoctekDesk::hold_keys(uint16_t keys, uint32_t duration_ms) {
  ESP_LOGI(TAG, "Raw keys %04X for %" PRIu32 " ms", keys, duration_ms);
  this->raw_active_ = true;
  this->motion_keys_ = 0;
  this->sender_hold_(keys, duration_ms);
}

void LoctekDesk::release_keys() { this->sender_release_(); }

// ================================================================ wake pin

void LoctekDesk::set_wake_level(bool high) {
  ESP_LOGI(TAG, "PIN 20 forced %s", high ? "high" : "low");
  this->wake_override_ = high ? 1 : 0;
}

void LoctekDesk::update_wake_pin_(uint32_t now) {
  if (this->wake_pin_ == nullptr)
    return;
  bool level;
  if (this->wake_override_ >= 0) {
    level = this->wake_override_ == 1;
  } else if (this->wake_mode_ == WAKE_ALWAYS) {
    level = true;
  } else {
    level = this->sending_ || now - this->last_activity_ms_ < WAKE_HOLD_MS;
  }
  if (level != this->wake_level_) {
    this->wake_level_ = level;
    this->wake_pin_->digital_write(level);
    ESP_LOGV(TAG, "PIN 20 %s", level ? "high" : "low");
  }
}

// ================================================================ commands

void LoctekDesk::go_to(float cm) {
  if (std::isnan(cm))
    return;
  if (this->refuse_on_error_("moving") || !this->duty_allows_(cm, "moving"))
    return;
  if (this->script_active_) {
    ESP_LOGW(TAG, "Not moving: '%s' is in progress", this->script_name_);
    return;
  }
  if (this->script_waiting_)
    this->cancel_script_("a new target");
  if (this->raw_active_) {
    this->sender_release_();
    this->raw_active_ = false;
  }
  float target = std::fmin(std::fmax(cm, this->min_height()), this->max_height());
  ESP_LOGI(TAG, "Go to %.1f cm (from %.1f)", target, this->height());
  this->pending_preset_ = -1;
  this->motion_.go_to(millis(), target);
  this->notify_state_();
}

void LoctekDesk::creep_to(float cm) {
  if (std::isnan(cm) || this->script_active_ || this->refuse_on_error_("creeping") ||
      !this->duty_allows_(cm, "creeping"))
    return;
  if (this->script_waiting_)
    this->cancel_script_("a new target");
  if (this->raw_active_) {
    this->sender_release_();
    this->raw_active_ = false;
  }
  ESP_LOGI(TAG, "Creep to %.1f cm (from %.1f)", cm, this->height());
  this->pending_preset_ = -1;
  this->motion_.creep_to(millis(), cm);
  this->notify_state_();
}

void LoctekDesk::stop() {
  ESP_LOGI(TAG, "Stop");
  this->pending_preset_ = -1;  // a stopped preset run says nothing about the preset
  if (this->script_waiting_)
    this->cancel_script_("stop");
  if (this->script_active_) {
    this->cancel_script_("stop");
    this->sender_release_();
  }
  if (this->raw_active_)
    this->sender_release_();
  this->motion_.stop(millis());
  this->notify_state_();
}

void LoctekDesk::run_action(DeskAction action) {
  bool harmless = action == ACTION_STOP || action == ACTION_WAKE || action == ACTION_CLEAR_LIMITS_SUSPECT;
  if (!harmless && this->refuse_on_error_("pressing keys"))
    return;
  switch (action) {
    case ACTION_STOP:
      this->stop();
      return;

    case ACTION_PRESET_1:
    case ACTION_PRESET_2:
    case ACTION_PRESET_3:
    case ACTION_PRESET_4: {
      int i = action - ACTION_PRESET_1;
      float to = std::isnan(this->preset_heights_[i]) ? this->max_height() : this->preset_heights_[i];
      if (!this->duty_allows_(to, "running the preset"))
        return;
      static const char *const names[] = {"preset 1", "preset 2", "preset 3", "preset 4"};
      this->start_script_(
          names[i], {{PRESET_KEYS[i], this->preset_tap_ms_, 0}},
          [this, i]() {
            this->pending_preset_ = i;
            this->pending_preset_ms_ = millis();
            this->preset_moved_ = false;
          },
          true);
      return;
    }

    case ACTION_SAVE_PRESET_1:
    case ACTION_SAVE_PRESET_2:
    case ACTION_SAVE_PRESET_3:
    case ACTION_SAVE_PRESET_4: {
      int i = action - ACTION_SAVE_PRESET_1;
      if (!this->motion_.height_live()) {
        ESP_LOGW(TAG, "Not saving preset %d: the current height is not known yet", i + 1);
        return;
      }
      static const char *const names[] = {"save preset 1", "save preset 2", "save preset 3", "save preset 4"};
      // M shows "S-"; the preset key then stores the current height in it.
      this->start_script_(names[i], {{proto::KEY_M, 150, 700}, {PRESET_KEYS[i], 150, 300}}, [this, i]() {
        this->preset_heights_[i] = this->height();
        this->publish_preset_(i);
        this->save_due_ms_ = millis() + 1000;
        ESP_LOGI(TAG, "Preset %d saved at %.1f cm", i + 1, this->height());
      });
      return;
    }

    case ACTION_WAKE: {
      // A one-frame tap lights the display without moving the desk; tap away
      // from the nearer end of travel.
      float mid = (this->min_height() + this->max_height()) / 2;
      uint16_t key = this->height() > mid ? proto::KEY_DOWN : proto::KEY_UP;
      this->start_script_("wake", {{key, 40, 0}}, nullptr, true);
      return;
    }

    case ACTION_CLEAR_LIMITS_SUSPECT:
      ESP_LOGI(TAG, "Box limits marked as trusted again");
      this->motion_.set_limits_suspect(false);
      this->upper_limit_missing_ = false;
      this->lower_limit_missing_ = false;
      this->save_due_ms_ = millis() + 1000;
      return;

    case ACTION_SET_LOWER_LIMIT:
    case ACTION_SET_UPPER_LIMIT: {
      bool upper = action == ACTION_SET_UPPER_LIMIT;
      float h = this->height();
      if (!this->motion_.height_live() || this->motion_.moving(millis())) {
        ESP_LOGW(TAG, "Not setting a limit: the desk must stand still with a known height");
        return;
      }
      // Never let the box's limits allow more than the firmware's own range, and
      // only set each one near its own end of travel.
      static constexpr float LIMIT_BAND = 5.0f;
      if (upper && (h > this->max_height() + 0.05f || h < this->max_height() - LIMIT_BAND)) {
        ESP_LOGW(TAG, "Not setting the upper limit at %.1f cm: it must be within %.0f cm below %.1f", h, LIMIT_BAND,
                 this->max_height());
        return;
      }
      if (!upper && (h < this->min_height() - 0.05f || h > this->min_height() + LIMIT_BAND)) {
        ESP_LOGW(TAG, "Not setting the lower limit at %.1f cm: it must be within %.0f cm above %.1f", h, LIMIT_BAND,
                 this->min_height());
        return;
      }
      uint16_t keys = proto::KEY_M | (upper ? proto::KEY_P2 : proto::KEY_P1);
      uint32_t beeps = this->beeps_;
      this->start_script_(upper ? "set upper limit" : "set lower limit", {{keys, LIMIT_HOLD_MS, 500}},
                          [this, upper, h, beeps]() {
                            // The box beeps when it stores a limit.
                            if (this->beeps_ == beeps) {
                              ESP_LOGW(TAG, "No beep: the box did not confirm the %s limit at %.1f cm",
                                       upper ? "upper" : "lower", h);
                              return;
                            }
                            ESP_LOGI(TAG, "%s limit set at %.1f cm (the box beeped)", upper ? "Upper" : "Lower", h);
                            if (upper)
                              this->upper_limit_missing_ = false;
                            else
                              this->lower_limit_missing_ = false;
                            if (!this->upper_limit_missing_ && !this->lower_limit_missing_ &&
                                this->motion_.limits_suspect()) {
                              ESP_LOGI(TAG, "Both box limits set again; trusting them");
                              this->motion_.set_limits_suspect(false);
                            }
                            this->save_due_ms_ = millis() + 1000;
                          });
      return;
    }

    case ACTION_CLEAR_LIMITS:
      if (this->motion_.moving(millis())) {
        ESP_LOGW(TAG, "Not clearing the limits while the desk moves");
        return;
      }
      uint32_t beeps = this->beeps_;
      this->start_script_("clear limits", {{proto::KEY_M | proto::KEY_DOWN, LIMIT_HOLD_MS, 500}}, [this, beeps]() {
        // Whether or not it beeped, treat the limits as gone: the safe side.
        ESP_LOGW(TAG, "Box limits cleared%s; guarding until both are set again",
                 this->beeps_ == beeps ? " (no beep, so maybe not)" : "");
        this->upper_limit_missing_ = true;
        this->lower_limit_missing_ = true;
        this->motion_.set_limits_suspect(true);
        this->save_due_ms_ = millis() + 1000;
      });
      return;
  }
}

// ================================================================ key sequences

void LoctekDesk::start_script_(const char *name, std::vector<KeyStep> steps, Done on_done, bool allows_motion) {
  if (this->script_active_ || this->script_waiting_) {
    ESP_LOGW(TAG, "Not running '%s': '%s' is in progress", name, this->script_name_);
    return;
  }
  if (this->raw_active_) {
    this->sender_release_();
    this->raw_active_ = false;
  }
  this->script_ = std::move(steps);
  this->script_done_ = std::move(on_done);
  this->script_allows_motion_ = allows_motion;
  this->script_name_ = name;
  this->script_pos_ = 0;
  this->script_waiting_ = true;
  this->script_queued_ms_ = millis();
  this->pending_preset_ = -1;
  // Keys are only pressed while the desk stands still.
  if (this->motion_.busy())
    this->motion_.stop(millis());
  ESP_LOGI(TAG, "Queued '%s'", name);
}

void LoctekDesk::cancel_script_(const char *why) {
  if (!this->script_active_ && !this->script_waiting_)
    return;
  ESP_LOGI(TAG, "Cancelled '%s' (%s)", this->script_name_, why);
  this->script_active_ = false;
  this->script_waiting_ = false;
  this->script_step_holding_ = false;
  this->script_done_ = nullptr;
}

void LoctekDesk::begin_script_step_(uint32_t now) {
  const KeyStep &step = this->script_[this->script_pos_];
  this->sender_hold_(step.keys, 0);
  this->script_step_holding_ = true;
  this->script_step_until_ = now + step.hold_ms;
}

void LoctekDesk::service_script_(uint32_t now) {
  if (this->script_waiting_) {
    bool still = this->motion_.phase() == motion::Phase::IDLE && !this->motion_.moving(now) && !this->sending_;
    if (still) {
      ESP_LOGI(TAG, "Running '%s'", this->script_name_);
      this->script_waiting_ = false;
      this->script_active_ = true;
      this->motion_keys_ = 0;
      this->begin_script_step_(now);
    } else if (now - this->script_queued_ms_ > SCRIPT_QUEUE_TIMEOUT_MS) {
      this->cancel_script_("the desk did not stand still");
    }
    return;
  }
  if (!this->script_active_)
    return;
  // A held combination (M+1, M+Down...) must never move the desk. If it does,
  // let go at once and hand the desk back to the motion controller's guard.
  if (!this->script_allows_motion_ && this->motion_.moving(now)) {
    ESP_LOGE(TAG, "The desk moved during '%s'; aborting it", this->script_name_);
    this->sender_release_();
    this->cancel_script_("the desk moved");
    return;
  }
  if (this->script_step_holding_) {
    if (static_cast<int32_t>(now - this->script_step_until_) >= 0) {
      this->sender_release_();
      this->script_step_holding_ = false;
      this->script_step_until_ = now + this->script_[this->script_pos_].after_ms;
    }
    return;
  }
  if (static_cast<int32_t>(now - this->script_step_until_) < 0 || this->sending_)
    return;
  this->script_pos_++;
  if (this->script_pos_ < this->script_.size()) {
    this->begin_script_step_(now);
    return;
  }
  this->script_active_ = false;
  ESP_LOGD(TAG, "Done '%s'", this->script_name_);
  Done done = std::move(this->script_done_);
  this->script_done_ = nullptr;
  if (done)
    done();
}

// ================================================================ motion

void LoctekDesk::service_motion_(uint32_t now) {
  int8_t out = this->motion_.update(now);
  motion::Outcome outcome = this->motion_.take_outcome();
  if (outcome != motion::Outcome::NONE)
    this->on_outcome_(outcome, now);
  if (this->motion_.take_learned()) {
    ESP_LOGD(TAG, "Learned: coast up %.2f, down %.2f; correction gain up %.1f, down %.1f", this->motion_.scale_up(),
             this->motion_.scale_down(), this->motion_.correction_gain_up(), this->motion_.correction_gain_down());
#ifdef USE_SENSOR
    if (this->coast_up_sensor_ != nullptr)
      this->coast_up_sensor_->publish_state(this->motion_.scale_up());
    if (this->coast_down_sensor_ != nullptr)
      this->coast_down_sensor_->publish_state(this->motion_.scale_down());
#endif
    this->save_due_ms_ = now + 5000;
  }

  // Learn where a preset we pressed took the desk.
  if (this->pending_preset_ >= 0) {
    // The key sequence stamps pending_preset_ms_ later than this loop's `now`.
    int32_t age = static_cast<int32_t>(now - this->pending_preset_ms_);
    if (age < 0)
      age = 0;
    bool mv = this->motion_.moving(now);
    if (mv)
      this->preset_moved_ = true;
    bool done = !mv && this->motion_.phase() == motion::Phase::IDLE && (this->preset_moved_ || age > 3000);
    if (done) {
      int i = this->pending_preset_;
      this->pending_preset_ = -1;
      if (this->display_text_ != "LoC" && this->motion_.height_live() &&
          (std::isnan(this->preset_heights_[i]) || this->preset_heights_[i] != this->height())) {
        this->preset_heights_[i] = this->height();
        ESP_LOGI(TAG, "Preset %d is at %.1f cm", i + 1, this->height());
        this->publish_preset_(i);
        this->save_due_ms_ = now + 1000;
      }
    } else if (age > 60000) {
      this->pending_preset_ = -1;
    }
  }

  this->direction_ = this->motion_.direction(now);
  if (this->script_active_ || this->raw_active_)
    return;
  uint16_t want = out > 0 ? proto::KEY_UP : (out < 0 ? proto::KEY_DOWN : proto::KEY_NONE);
  if (want == this->motion_keys_)
    return;
  if (want != proto::KEY_NONE) {
    this->sender_hold_(want, 0);
  } else {
    this->sender_release_();
  }
  this->motion_keys_ = want;
}

void LoctekDesk::on_outcome_(motion::Outcome outcome, uint32_t now) {
  const char *name = motion::outcome_name(outcome);
  // We stepped in (stop, guard, a new target), so a preset run didn't finish on its own.
  this->pending_preset_ = -1;
  switch (outcome) {
    case motion::Outcome::REACHED:
    case motion::Outcome::NEAR:
    case motion::Outcome::STOPPED:
      ESP_LOGI(TAG, "Move ended: %s at %.1f cm (target %.1f)", name, this->height(), this->target());
      break;
    case motion::Outcome::GUARD:
      ESP_LOGE(TAG, "Stopped the desk at %.1f cm: it went past the limits; the box's own limits look lost",
               this->height());
      break;
    default:
      ESP_LOGW(TAG, "Move ended: %s at %.1f cm (target %.1f)", name, this->height(), this->target());
      break;
  }
#ifdef USE_TEXT_SENSOR
  if (this->result_sensor_ != nullptr)
    this->result_sensor_->publish_state(name);
#endif
  this->save_due_ms_ = now + 3000;
  this->notify_state_();
}

// ================================================================ duty cycle

void LoctekDesk::track_duty_(uint32_t now) {
  bool running = this->motion_.moving(now) || this->motion_.phase() == motion::Phase::DRIVE;
  this->heat_.update(now, running);
  if (this->heat_restore_epoch_ != 0) {
    uint32_t e = this->epoch_now_();
    if (e != 0) {
      // Off-time since the last save; the time since boot is already counted.
      float off = static_cast<float>(e) - this->heat_restore_epoch_ - millis() / 1000.0f;
      if (off > 0) {
        this->heat_.cool_for(off);
        ESP_LOGI(TAG, "Motors rested %.0f s while the ESP was off; heat now %.0f s", off, this->heat_.level());
      }
      this->heat_restore_epoch_ = 0;
    }
  }
  bool stopped = this->was_moving_ && !running;
  this->was_moving_ = running;
  float change = std::fabs(this->heat_.level() - this->heat_saved_level_);
  if ((stopped && change >= 0.5f) || (change >= 5.0f && now - this->heat_saved_ms_ > 60000))
    this->save_heat_(now);
}

void LoctekDesk::save_heat_(uint32_t now) {
  HeatSaved s{this->heat_.level(), this->epoch_now_()};
  this->heat_pref_.save(&s);
  this->heat_saved_level_ = s.level;
  this->heat_saved_ms_ = now;
}

uint32_t LoctekDesk::epoch_now_() const {
#ifdef USE_TIME
  if (this->clock_ != nullptr) {
    auto t = this->clock_->now();
    if (t.is_valid())
      return static_cast<uint32_t>(t.timestamp);
  }
#endif
  return 0;
}

bool LoctekDesk::duty_allows_(float cm, const char *what) {
  // A full-speed move covers ~7 cm/s, plus the soft start and stop.
  float dist = this->motion_.has_height() ? std::fabs(cm - this->height()) : 45.0f;
  float seconds = dist / 7.0f + 1.5f;
  if (this->heat_.allows(seconds))
    return true;
  ESP_LOGW(TAG, "Not %s: the motors need %.0f s more rest (duty cycle %.0f of %.0f s)", what,
           this->heat_.wait_for(seconds), this->heat_.level(), this->heat_.limit());
#ifdef USE_TEXT_SENSOR
  if (this->result_sensor_ != nullptr)
    this->result_sensor_->publish_state("duty_cycle");
#endif
  return false;
}

bool LoctekDesk::refuse_on_error_(const char *what) {
  if (!this->display_error_)
    return false;
  ESP_LOGW(TAG, "Not %s: the control box shows %s", what, this->display_text_.c_str());
#ifdef USE_TEXT_SENSOR
  if (this->result_sensor_ != nullptr)
    this->result_sensor_->publish_state("box_error");
#endif
  return true;
}

// ================================================================ state

void LoctekDesk::notify_state_() {
  for (auto &cb : this->state_callbacks_)
    cb();
}

void LoctekDesk::publish_state_(uint32_t now) {
  bool changed = false;
  if (this->motion_.has_height() && this->height() != this->published_height_) {
    this->published_height_ = this->height();
#ifdef USE_SENSOR
    if (this->height_sensor_ != nullptr)
      this->height_sensor_->publish_state(this->published_height_);
#endif
    changed = true;
  }
  if (this->has_target() != this->published_has_target_ ||
      (this->has_target() && this->target() != this->published_target_)) {
    this->published_has_target_ = this->has_target();
    this->published_target_ = this->target();
    changed = true;
  }
  bool moving = this->motion_.moving(now) || this->motion_.phase() == motion::Phase::DRIVE;
  int8_t dir = moving ? this->direction_ : 0;
  if (dir != this->published_direction_ || moving != this->published_moving_) {
    this->published_direction_ = dir;
    this->published_moving_ = moving;
#ifdef USE_BINARY_SENSOR
    if (this->moving_sensor_ != nullptr)
      this->moving_sensor_->publish_state(moving);
#endif
    changed = true;
  }
#ifdef USE_BINARY_SENSOR
  if (this->suspect_sensor_ != nullptr && this->suspect_sensor_->state != this->motion_.limits_suspect())
    this->suspect_sensor_->publish_state(this->motion_.limits_suspect());
  if (this->duty_sensor_ != nullptr && this->duty_sensor_->state != this->duty_exceeded_())
    this->duty_sensor_->publish_state(this->duty_exceeded_());
#endif
#ifdef USE_SENSOR
  if (this->motor_time_sensor_ != nullptr && now - this->last_duty_publish_ms_ > 10000) {
    this->last_duty_publish_ms_ = now;
    float s = std::round(this->heat_.level());
    if (std::isnan(this->motor_time_sensor_->state) || this->motor_time_sensor_->state != s)
      this->motor_time_sensor_->publish_state(s);
  }
#endif
#ifdef USE_TEXT_SENSOR
  if (this->status_sensor_ != nullptr) {
    const char *status;
    if (this->display_error_) {
      status = "error";
    } else if (this->motion_.limits_suspect() && !moving) {
      status = "limits_suspect";
    } else if (this->script_active_ || this->script_waiting_) {
      status = "keys";
    } else if (this->has_target()) {
      status = "to_target";
    } else if (moving) {
      status = dir > 0 ? "moving_up" : "moving_down";
    } else {
      status = "idle";
    }
    if (this->published_status_ != status) {
      this->published_status_ = status;
      this->status_sensor_->publish_state(status);
    }
  }
#endif
  if (changed)
    this->notify_state_();
}

void LoctekDesk::publish_preset_(int index) {
#ifdef USE_SENSOR
  sensor::Sensor *s = this->preset_sensors_[index];
  if (s != nullptr && !std::isnan(this->preset_heights_[index]))
    s->publish_state(this->preset_heights_[index]);
#endif
}

void LoctekDesk::save_state_() {
  if (this->motion_.busy()) {
    this->save_due_ms_ = millis() + 3000;  // the height will change; save once it settles
    return;
  }
  this->save_due_ms_ = 0;
  SavedState s{};
  s.version = STATE_VERSION;
  s.height = this->motion_.has_height() ? this->height() : NAN;
  s.scale_up = this->motion_.scale_up();
  s.scale_down = this->motion_.scale_down();
  s.limits_suspect = this->motion_.limits_suspect();
  for (int i = 0; i < 4; i++)
    s.preset_heights[i] = this->preset_heights_[i];
  s.upper_limit_missing = this->upper_limit_missing_;
  s.lower_limit_missing = this->lower_limit_missing_;
  s.gain_up = this->motion_.correction_gain_up();
  s.gain_down = this->motion_.correction_gain_down();
  if (std::memcmp(&s, &this->saved_, sizeof(s)) == 0)
    return;
  this->saved_ = s;
  this->pref_.save(&s);
  ESP_LOGD(TAG, "Saved state (height %.1f)", s.height);
}

// ================================================================ diagnostics

void LoctekDesk::log_frame_change_(uint8_t dir, const uint8_t *f, size_t n, uint32_t now) {
  if (!this->log_frames_ || n < 3)
    return;
  uint8_t type = f[2];
  size_t keep = n < sizeof(this->last_frame_[0][0]) ? n : sizeof(this->last_frame_[0][0]);
  if (this->last_frame_len_[dir][type] == n && std::memcmp(this->last_frame_[dir][type], f, keep) == 0) {
    this->frame_repeat_[dir][type]++;
    return;
  }
  char hex[3 * proto::MAX_FRAME + 1];
  size_t pos = 0;
  for (size_t i = 0; i < n && pos + 3 < sizeof(hex); i++)
    pos += snprintf(hex + pos, sizeof(hex) - pos, "%02X ", f[i]);
  ESP_LOGD(TAG, "%" PRIu32 " %s %s(previous one x%" PRIu32 ")", now, DIR_NAMES[dir], hex,
           this->frame_repeat_[dir][type]);
  std::memcpy(this->last_frame_[dir][type], f, keep);
  this->last_frame_len_[dir][type] = n;
  this->frame_repeat_[dir][type] = 1;
}

void LoctekDesk::log_stats() {
  uint32_t now = millis();
  uint32_t span = now - this->stats_since_;
  if (span == 0)
    span = 1;
  char types[160];
  size_t pos = 0;
  for (int t = 0; t < 256 && pos + 16 < sizeof(types); t++) {
    if (this->count_type_[t] == 0)
      continue;
    pos += snprintf(types + pos, sizeof(types) - pos, "%02X:%.1f/s ", t, this->count_type_[t] * 1000.0f / span);
    this->count_type_[t] = 0;
  }
  types[pos] = '\0';
  int level = this->log_frames_ || this->count_bad_crc_ > 0 ? ESPHOME_LOG_LEVEL_DEBUG : ESPHOME_LOG_LEVEL_VERBOSE;
  esp_log_printf_(level, TAG, __LINE__,
                  "Stats %.1fs: rx %s| bad crc %" PRIu32 ", bad frame %" PRIu32 " | tx %" PRIu32 " | sense %" PRIu32
                  " (echo %" PRIu32 ", other %" PRIu32 ", bad %" PRIu32 ") | motor heat %.0f s | %s",
                  span / 1000.0f, types, this->count_bad_crc_, this->count_bad_frame_, this->count_tx_,
                  this->count_sense_frames_, this->count_sense_echo_, this->count_sense_foreign_,
                  this->count_sense_bad_, this->heat_.level(), motion::phase_name(this->motion_.phase()));
  this->count_bad_crc_ = this->count_bad_frame_ = this->count_tx_ = 0;
  this->count_sense_frames_ = this->count_sense_echo_ = this->count_sense_foreign_ = this->count_sense_bad_ = 0;
  this->stats_since_ = now;
}

}  // namespace loctek_desk
}  // namespace esphome
