#pragma once

// LoctekMotion control-box serial protocol (9600 8N1).
//
// Frame: 9B <len> <type> <payload...> <crc_hi> <crc_lo> 9D
//   len  counts every byte after itself, the closing 9D included.
//   crc  CRC-16/MODBUS over <len> <type> <payload...>, sent high byte first.
//
// This file has no ESPHome dependencies so it can be unit-tested on a PC.

#include <cstddef>
#include <cstdint>

namespace esphome {
namespace loctek_desk {
namespace proto {

static constexpr uint8_t FRAME_START = 0x9B;
static constexpr uint8_t FRAME_END = 0x9D;
static constexpr size_t MAX_FRAME = 24;

// Frame types sent by the control box.
static constexpr uint8_t TYPE_POLL = 0x11;     // key-state poll / heartbeat
static constexpr uint8_t TYPE_DISPLAY = 0x12;  // three 7-segment bytes
static constexpr uint8_t TYPE_SLEEP = 0x13;    // sent around display sleep
static constexpr uint8_t TYPE_BEEP = 0x14;     // the handset beeps (e.g. a setting was stored)
static constexpr uint8_t TYPE_KEEPALIVE = 0x15;
// Frame type sent by a handset.
static constexpr uint8_t TYPE_KEYS = 0x02;

// Key bitmask: low byte is the first payload byte, high byte the second.
static constexpr uint16_t KEY_NONE = 0x0000;
static constexpr uint16_t KEY_UP = 0x0001;
static constexpr uint16_t KEY_DOWN = 0x0002;
static constexpr uint16_t KEY_P1 = 0x0004;
static constexpr uint16_t KEY_P2 = 0x0008;
static constexpr uint16_t KEY_P3 = 0x0010;  // "stand" icon on 4-preset handsets
static constexpr uint16_t KEY_M = 0x0020;
static constexpr uint16_t KEY_ALARM = 0x0040;
static constexpr uint16_t KEY_P4 = 0x0100;  // "sit" icon on 4-preset handsets

uint16_t crc16_modbus(const uint8_t *data, size_t len);

// Writes the 8-byte key frame for `keys` into `out` and returns 8.
size_t build_key_frame(uint16_t keys, uint8_t *out);

// Byte-at-a-time frame reader. Validates length, end byte and CRC, and resyncs
// on garbage by rescanning the bytes it already buffered.
class FrameParser {
 public:
  enum Result : uint8_t { NONE, FRAME, BAD_CRC, BAD_FRAME };

  Result feed(uint8_t byte);
  // Valid after feed() returned FRAME: the whole frame, 9B..9D.
  const uint8_t *frame() const { return this->frame_; }
  size_t size() const { return this->frame_len_; }
  uint8_t type() const { return this->frame_[2]; }
  const uint8_t *payload() const { return this->frame_ + 3; }
  size_t payload_size() const { return this->frame_len_ - 6; }

 protected:
  Result feed_one_(uint8_t byte);
  Result resync_(Result reason);

  uint8_t buf_[MAX_FRAME];
  size_t len_{0};
  uint8_t frame_[MAX_FRAME];
  size_t frame_len_{0};
};

// One 7-segment glyph: bits 0..6 are segments a..g, bit 7 the decimal point.
// Returns the character it shows, '?' when unknown, ' ' for blank.
char segment_char(uint8_t seg);

struct Display {
  char text[12];  // e.g. "71.5", "100", "LoC", "E01", "S-"
  bool blank;     // all three digits dark
  bool numeric;   // a height reading
  float value;    // the reading when numeric
};

Display decode_display(const uint8_t seg[3]);

}  // namespace proto
}  // namespace loctek_desk
}  // namespace esphome
