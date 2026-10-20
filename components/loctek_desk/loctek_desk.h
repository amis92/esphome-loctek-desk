#pragma once

#include "esphome/core/component.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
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
#ifdef USE_SENSOR
  void set_height_sensor(sensor::Sensor *s) { this->height_sensor_ = s; }
#endif
#ifdef USE_TEXT_SENSOR
  void set_display_sensor(text_sensor::TextSensor *s) { this->display_sensor_ = s; }
#endif

  // Key sending. Holds `keys` for `duration_ms` (0 = until release()), then
  // sends release frames (no key) so the box ramps down softly.
  void hold_keys(uint16_t keys, uint32_t duration_ms);
  void release_keys();
  bool is_sending() const { return this->sending_; }

  // Diagnostics / experiments.
  void set_wake_level(bool high);
  void log_stats();

  // State.
  bool has_height() const { return this->have_height_; }
  float height() const { return this->height_; }
  uint32_t last_height_ms() const { return this->last_height_ms_; }
  bool box_awake() const { return millis() - this->last_poll_ms_ < 300; }

 protected:
  void read_desk_();
  void read_sense_();
  void handle_frame_(const proto::FrameParser &p);
  void handle_sense_frame_(const proto::FrameParser &p);
  void send_keys_now_(uint16_t keys);
  void service_tx_(uint32_t now);
  void update_wake_pin_(uint32_t now);
  void log_frame_change_(uint8_t dir, const uint8_t *frame, size_t len, uint32_t now);

  // Hardware.
  GPIOPin *wake_pin_{nullptr};
  WakeMode wake_mode_{WAKE_ALWAYS};
  bool wake_level_{false};
  int8_t wake_override_{-1};  // -1 none, 0 low, 1 high (set_wake_level)
  uart::UARTComponent *sense_uart_{nullptr};

  // Frame readers.
  proto::FrameParser parser_;
  proto::FrameParser sense_parser_;

  // Key sender.
  TxMode tx_mode_{TX_ON_POLL};
  uint32_t tx_interval_{50};
  uint8_t release_frames_{6};
  bool sending_{false};
  uint16_t keys_{0};
  uint32_t hold_until_{0};  // 0 = indefinitely
  bool holding_{false};
  uint8_t release_left_{0};
  uint32_t last_tx_ms_{0};
  bool poll_pending_{false};
  uint16_t last_sent_keys_{0};
  uint32_t echo_expected_{0};
  HighFrequencyLoopRequester high_freq_;

  // Box state.
  uint32_t last_poll_ms_{0};
  uint32_t last_display_ms_{0};
  uint32_t last_height_ms_{0};
  bool have_height_{false};
  float height_{0};
  std::string display_text_;
  uint8_t last_display_raw_[3]{0xFF, 0xFF, 0xFF};
  uint32_t last_activity_ms_{0};

  // Diagnostics.
  bool log_frames_{true};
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

#ifdef USE_SENSOR
  sensor::Sensor *height_sensor_{nullptr};
#endif
#ifdef USE_TEXT_SENSOR
  text_sensor::TextSensor *display_sensor_{nullptr};
#endif
};

}  // namespace loctek_desk
}  // namespace esphome
