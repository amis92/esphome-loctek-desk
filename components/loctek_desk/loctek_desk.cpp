#include "loctek_desk.h"

#include "esphome/core/log.h"

#include <cinttypes>
#include <cstring>

namespace esphome {
namespace loctek_desk {

static const char *const TAG = "loctek_desk";

static constexpr uint8_t DIR_RX = 0;
static constexpr uint8_t DIR_TX = 1;
static constexpr uint8_t DIR_SENSE = 2;
static const char *const DIR_NAMES[] = {"RX", "TX", "SENSE"};

// How long the box may stay silent before it counts as asleep.
static constexpr uint32_t POLL_TIMEOUT_MS = 300;
// How long to wait for the box to wake after raising PIN 20.
static constexpr uint32_t WAKE_WAIT_MS = 1500;
// Keep PIN 20 up this long after the last key frame (on-demand mode).
static constexpr uint32_t WAKE_HOLD_MS = 15000;
// In poll mode, send anyway when no poll arrived for this long.
static constexpr uint32_t POLL_FALLBACK_MS = 120;
static constexpr uint32_t STATS_INTERVAL_MS = 10000;

void LoctekDesk::setup() {
  if (this->wake_pin_ != nullptr) {
    this->wake_pin_->setup();
    this->wake_level_ = this->wake_mode_ == WAKE_ALWAYS;
    this->wake_pin_->digital_write(this->wake_level_);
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
#ifdef USE_SENSOR
  LOG_SENSOR("  ", "Height", this->height_sensor_);
#endif
#ifdef USE_TEXT_SENSOR
  LOG_TEXT_SENSOR("  ", "Display", this->display_sensor_);
#endif
}

void LoctekDesk::loop() {
  uint32_t now = millis();
  this->read_desk_();
  if (this->sense_uart_ != nullptr)
    this->read_sense_();
  this->service_tx_(millis());
  this->update_wake_pin_(millis());
  if (now - this->stats_since_ >= STATS_INTERVAL_MS)
    this->log_stats();
}

// ---------------------------------------------------------------- receiving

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
    case proto::TYPE_DISPLAY: {
      if (p.payload_size() < 3)
        break;
      this->last_display_ms_ = now;
      const uint8_t *seg = p.payload();
      proto::Display d = proto::decode_display(seg);
      if (d.numeric) {
        this->last_height_ms_ = now;
        if (!this->have_height_ || d.value != this->height_) {
          this->height_ = d.value;
          this->have_height_ = true;
#ifdef USE_SENSOR
          if (this->height_sensor_ != nullptr)
            this->height_sensor_->publish_state(d.value);
#endif
        }
      }
      if (std::memcmp(seg, this->last_display_raw_, 3) != 0) {
        std::memcpy(this->last_display_raw_, seg, 3);
        if (this->display_text_ != d.text) {
          this->display_text_ = d.text;
          ESP_LOGD(TAG, "Display: '%s' (%02X %02X %02X)", d.text, seg[0], seg[1], seg[2]);
#ifdef USE_TEXT_SENSOR
          if (this->display_sensor_ != nullptr)
            this->display_sensor_->publish_state(this->display_text_);
#endif
        }
      }
      break;
    }
    default:
      break;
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

// ---------------------------------------------------------------- sending

void LoctekDesk::hold_keys(uint16_t keys, uint32_t duration_ms) {
  uint32_t now = millis();
  ESP_LOGD(TAG, "Hold keys %04X for %" PRIu32 " ms", keys, duration_ms);
  this->keys_ = keys;
  this->holding_ = true;
  this->hold_until_ = duration_ms == 0 ? 0 : now + duration_ms;
  if (this->hold_until_ == 0 && duration_ms != 0)
    this->hold_until_ = 1;
  this->release_left_ = 0;
  this->last_activity_ms_ = now;
  if (!this->sending_) {
    this->sending_ = true;
    this->poll_pending_ = false;
    this->high_freq_.start();
  }
}

void LoctekDesk::release_keys() {
  if (!this->sending_ || !this->holding_)
    return;
  ESP_LOGD(TAG, "Release keys");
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
  if (this->wake_mode_ == WAKE_ON_DEMAND && !this->box_awake() && now - this->last_activity_ms_ < WAKE_WAIT_MS)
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

// ---------------------------------------------------------------- wake pin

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
    ESP_LOGD(TAG, "PIN 20 %s", level ? "high" : "low");
  }
}

// ---------------------------------------------------------------- diagnostics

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
  ESP_LOGD(TAG,
           "Stats %.1fs: rx %s| bad crc %" PRIu32 ", bad frame %" PRIu32 " | tx %" PRIu32
           " | sense %" PRIu32 " (echo %" PRIu32 ", other %" PRIu32 ", bad %" PRIu32 ") | PIN20 %s",
           span / 1000.0f, types, this->count_bad_crc_, this->count_bad_frame_, this->count_tx_,
           this->count_sense_frames_, this->count_sense_echo_, this->count_sense_foreign_, this->count_sense_bad_,
           this->wake_level_ ? "high" : "low");
  this->count_bad_crc_ = this->count_bad_frame_ = this->count_tx_ = 0;
  this->count_sense_frames_ = this->count_sense_echo_ = this->count_sense_foreign_ = this->count_sense_bad_ = 0;
  this->stats_since_ = now;
}

}  // namespace loctek_desk
}  // namespace esphome
