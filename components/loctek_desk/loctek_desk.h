#pragma once

#include <functional>
#include <string>
#include <vector>

#include "esphome/core/component.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/preferences.h"
#include "esphome/components/uart/uart.h"
#ifdef USE_SENSOR
#include "esphome/components/sensor/sensor.h"
#endif
#ifdef USE_TEXT_SENSOR
#include "esphome/components/text_sensor/text_sensor.h"
#endif
#ifdef USE_BINARY_SENSOR
#include "esphome/components/binary_sensor/binary_sensor.h"
#endif
#ifdef USE_TIME
#include "esphome/components/time/real_time_clock.h"
#endif

#include "heat.h"
#include "motion.h"
#include "protocol.h"

namespace esphome {
namespace loctek_desk {

enum TxMode : uint8_t {
  TX_INTERVAL = 0,  // send the held keys every tx_interval ms
  TX_ON_POLL = 1,   // answer each poll (0x11) from the box, like a handset does
};

enum WakeMode : uint8_t {
  WAKE_ALWAYS = 0,     // keep PIN 20 high all the time
  WAKE_ON_DEMAND = 1,  // raise PIN 20 only while talking to the box
};

// Things the buttons (and automations) can ask for.
enum DeskAction : uint8_t {
  ACTION_STOP = 0,
  ACTION_PRESET_1,
  ACTION_PRESET_2,
  ACTION_PRESET_3,
  ACTION_PRESET_4,
  ACTION_SAVE_PRESET_1,
  ACTION_SAVE_PRESET_2,
  ACTION_SAVE_PRESET_3,
  ACTION_SAVE_PRESET_4,
  ACTION_WAKE,              // light the display so the height is read again
  ACTION_CLEAR_LIMITS_SUSPECT,
  // The box's own height limits (HS13B-1 handset procedures; two beeps confirm).
  ACTION_SET_LOWER_LIMIT,  // hold M+1 at the current height
  ACTION_SET_UPPER_LIMIT,  // hold M+2 at the current height
  ACTION_CLEAR_LIMITS,     // hold M+Down
};

class LoctekDesk : public Component, public uart::UARTDevice {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  // Configuration.
  void set_wake_pin(GPIOPin *pin) { this->wake_pin_ = pin; }
  void set_wake_mode(WakeMode mode) { this->wake_mode_ = mode; }
  void set_sense_uart(uart::UARTComponent *uart) { this->sense_uart_ = uart; }
  void set_tx_mode(TxMode mode) { this->tx_mode_ = mode; }
  void set_tx_interval(uint32_t ms) { this->tx_interval_ = ms; }
  void set_release_frames(uint8_t n) { this->release_frames_ = n; }
  void set_log_frames(bool on) { this->log_frames_ = on; }
  void set_min_height(float cm) { this->motion_cfg_.min_height = cm; }
  void set_max_height(float cm) { this->motion_cfg_.max_height = cm; }
  void set_duty_limit(uint32_t seconds) { this->heat_.configure(seconds, 2.0f / 18.0f); }
#ifdef USE_TIME
  // Wall clock, so cooling while the ESP was off counts towards the duty cycle.
  void set_clock(time::RealTimeClock *clock) { this->clock_ = clock; }
#endif
  void set_preset_tap_ms(uint32_t ms) { this->preset_tap_ms_ = ms; }

  // Entities.
#ifdef USE_SENSOR
  void set_height_sensor(sensor::Sensor *s) { this->height_sensor_ = s; }
  void set_motor_time_sensor(sensor::Sensor *s) { this->motor_time_sensor_ = s; }
  void set_coast_up_sensor(sensor::Sensor *s) { this->coast_up_sensor_ = s; }
  void set_coast_down_sensor(sensor::Sensor *s) { this->coast_down_sensor_ = s; }
  void set_preset_height_sensor(int index, sensor::Sensor *s) { this->preset_sensors_[index] = s; }
#endif
#ifdef USE_TEXT_SENSOR
  void set_display_sensor(text_sensor::TextSensor *s) { this->display_sensor_ = s; }
  void set_status_sensor(text_sensor::TextSensor *s) { this->status_sensor_ = s; }
  void set_result_sensor(text_sensor::TextSensor *s) { this->result_sensor_ = s; }
#endif
#ifdef USE_BINARY_SENSOR
  void set_moving_binary_sensor(binary_sensor::BinarySensor *s) { this->moving_sensor_ = s; }
  void set_limits_suspect_binary_sensor(binary_sensor::BinarySensor *s) { this->suspect_sensor_ = s; }
  void set_duty_binary_sensor(binary_sensor::BinarySensor *s) { this->duty_sensor_ = s; }
#endif

  // Commands.
  void go_to(float cm);
  // Small steps until the display reaches `cm` (used to set the box's limits).
  void creep_to(float cm);
  void move_up() { this->go_to(this->motion_cfg_.max_height); }
  void move_down() { this->go_to(this->motion_cfg_.min_height); }
  void stop();
  void run_action(DeskAction action);

  // Raw key access for diagnostics: bypasses the motion controller.
  void hold_keys(uint16_t keys, uint32_t duration_ms);
  void release_keys();
  void set_wake_level(bool high);
  void log_stats();

  // State, for the entities.
  bool has_height() const { return this->motion_.has_height(); }
  float height() const { return this->motion_.shown(); }
  bool has_target() const { return this->motion_.has_target(); }
  float target() const { return this->motion_.target(); }
  int8_t direction() const { return this->direction_; }
  float min_height() const { return this->motion_cfg_.min_height; }
  float max_height() const { return this->motion_cfg_.max_height; }
  bool limits_suspect() const { return this->motion_.limits_suspect(); }
  // Called whenever the height, target or direction changes.
  void add_on_state_callback(std::function<void()> &&cb) { this->state_callbacks_.push_back(std::move(cb)); }
  motion::MotionController &motion() { return this->motion_; }

 protected:
  struct KeyStep {
    uint16_t keys;
    uint32_t hold_ms;
    uint32_t after_ms;
  };
  using Done = std::function<void()>;

  // Receiving.
  void read_desk_();
  void read_sense_();
  void handle_frame_(const proto::FrameParser &p);
  void handle_display_(const uint8_t seg[3], uint32_t now);
  void handle_sense_frame_(const proto::FrameParser &p);

  // Sending.
  void sender_hold_(uint16_t keys, uint32_t duration_ms);
  void sender_release_();
  void send_keys_now_(uint16_t keys);
  void service_tx_(uint32_t now);
  void update_wake_pin_(uint32_t now);

  // Key sequences (presets, saving a preset, the limit procedures).
  void start_script_(const char *name, std::vector<KeyStep> steps, Done on_done = nullptr,
                     bool allows_motion = false);
  void service_script_(uint32_t now);
  void begin_script_step_(uint32_t now);
  void cancel_script_(const char *why);

  // Motion and state.
  void service_motion_(uint32_t now);
  void on_outcome_(motion::Outcome outcome, uint32_t now);
  void track_duty_(uint32_t now);
  bool duty_exceeded_() const { return this->heat_.exceeded(); }
  // Whether a move to `cm` fits the duty-cycle budget; logs why not.
  bool duty_allows_(float cm, const char *what);
  void save_heat_(uint32_t now);
  bool refuse_on_error_(const char *what);
  uint32_t epoch_now_() const;
  void publish_state_(uint32_t now);
  void notify_state_();
  void save_state_();
  void publish_preset_(int index);
  void log_frame_change_(uint8_t dir, const uint8_t *frame, size_t len, uint32_t now);

  // Hardware.
  GPIOPin *wake_pin_{nullptr};
  WakeMode wake_mode_{WAKE_ALWAYS};
  bool wake_level_{false};
  int8_t wake_override_{-1};  // -1 none, 0 low, 1 high (set_wake_level)
  uart::UARTComponent *sense_uart_{nullptr};
  proto::FrameParser parser_;
  proto::FrameParser sense_parser_;

  // Key sender.
  TxMode tx_mode_{TX_ON_POLL};
  uint32_t tx_interval_{50};
  uint8_t release_frames_{6};
  bool sending_{false};
  uint16_t keys_{0};
  uint32_t hold_until_{0};  // 0 = until released
  bool holding_{false};
  uint8_t release_left_{0};
  uint32_t last_tx_ms_{0};
  bool poll_pending_{false};
  uint16_t last_sent_keys_{0};
  uint32_t echo_expected_{0};
  uint32_t last_activity_ms_{0};
  HighFrequencyLoopRequester high_freq_;

  // Who owns the sender: the motion controller, a key script, or raw diagnostics.
  uint16_t motion_keys_{0};
  bool raw_active_{false};
  std::vector<KeyStep> script_;
  Done script_done_;
  const char *script_name_{""};
  size_t script_pos_{0};
  bool script_active_{false};
  bool script_allows_motion_{false};  // presets move the desk; limit procedures must not
  bool script_waiting_{false};  // queued until the desk stands still
  uint32_t script_queued_ms_{0};
  bool script_step_holding_{false};
  uint32_t script_step_until_{0};
  uint32_t preset_tap_ms_{250};

  // Motion.
  motion::Config motion_cfg_{};
  motion::MotionController motion_;
  int8_t direction_{0};
  float published_height_{-1};
  float published_target_{-1};
  bool published_has_target_{false};
  int8_t published_direction_{0};
  bool published_moving_{false};
  std::string published_status_;
  int8_t pending_preset_{-1};  // preset key we pressed, to learn where it goes
  uint32_t pending_preset_ms_{0};
  bool preset_moved_{false};
  float preset_heights_[4]{NAN, NAN, NAN, NAN};

  // Box state.
  uint32_t last_poll_ms_{0};
  uint32_t last_display_ms_{0};
  std::string display_text_;
  uint8_t last_display_raw_[3]{0xFF, 0xFF, 0xFF};
  bool display_error_{false};
  uint32_t beeps_{0};  // beep frames (0x14) seen

  // Duty cycle: motor heat, saved with a wall-clock time.
  MotorHeat heat_;
  struct HeatSaved {
    float level;
    uint32_t epoch;  // 0: no wall clock at the time
  } __attribute__((packed));
  ESPPreferenceObject heat_pref_;
  float heat_saved_level_{0};
  uint32_t heat_saved_ms_{0};
  uint32_t heat_restore_epoch_{0};  // waiting for the clock to credit the cooling
  bool was_moving_{false};
  uint32_t last_duty_publish_ms_{0};
#ifdef USE_TIME
  time::RealTimeClock *clock_{nullptr};
#endif

  // Persistence.
  struct SavedState {
    uint8_t version;
    float height;
    float scale_up;
    float scale_down;
    bool limits_suspect;
    bool unused;  // was the child lock: that lives in the handset, the box never sees it
    float preset_heights[4];
    // After the box's limits were cleared: which ones are still missing.
    bool upper_limit_missing;
    bool lower_limit_missing;
    // Version 2.
    float gain_up;
    float gain_down;
  } __attribute__((packed));
  bool upper_limit_missing_{false};
  bool lower_limit_missing_{false};
  ESPPreferenceObject pref_;
  SavedState saved_{};
  uint32_t save_due_ms_{0};

  // Diagnostics.
  bool log_frames_{false};
  uint32_t stats_since_{0};
  uint32_t count_type_[256]{};
  uint32_t count_bad_crc_{0};
  uint32_t count_bad_frame_{0};
  uint32_t count_tx_{0};
  uint32_t count_sense_frames_{0};
  uint32_t count_sense_echo_{0};
  uint32_t count_sense_foreign_{0};
  uint32_t count_sense_bad_{0};
  // Last frame logged per direction (RX, TX, sense) and type, to log changes only.
  uint8_t last_frame_[3][256][12]{};
  uint8_t last_frame_len_[3][256]{};
  uint32_t frame_repeat_[3][256]{};

  std::vector<std::function<void()>> state_callbacks_;

#ifdef USE_SENSOR
  sensor::Sensor *height_sensor_{nullptr};
  sensor::Sensor *motor_time_sensor_{nullptr};
  sensor::Sensor *coast_up_sensor_{nullptr};
  sensor::Sensor *coast_down_sensor_{nullptr};
  sensor::Sensor *preset_sensors_[4]{nullptr, nullptr, nullptr, nullptr};
#endif
#ifdef USE_TEXT_SENSOR
  text_sensor::TextSensor *display_sensor_{nullptr};
  text_sensor::TextSensor *status_sensor_{nullptr};
  text_sensor::TextSensor *result_sensor_{nullptr};
#endif
#ifdef USE_BINARY_SENSOR
  binary_sensor::BinarySensor *moving_sensor_{nullptr};
  binary_sensor::BinarySensor *suspect_sensor_{nullptr};
  binary_sensor::BinarySensor *duty_sensor_{nullptr};
#endif
};

}  // namespace loctek_desk
}  // namespace esphome
