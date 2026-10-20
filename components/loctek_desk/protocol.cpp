#include "protocol.h"

#include <cstring>

namespace esphome {
namespace loctek_desk {
namespace proto {

uint16_t crc16_modbus(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; bit++)
      crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
  }
  return crc;
}

size_t build_key_frame(uint16_t keys, uint8_t *out) {
  out[0] = FRAME_START;
  out[1] = 0x06;
  out[2] = TYPE_KEYS;
  out[3] = keys & 0xFF;
  out[4] = keys >> 8;
  uint16_t crc = crc16_modbus(out + 1, 4);
  out[5] = crc >> 8;
  out[6] = crc & 0xFF;
  out[7] = FRAME_END;
  return 8;
}

FrameParser::Result FrameParser::feed(uint8_t byte) { return this->feed_one_(byte); }

FrameParser::Result FrameParser::feed_one_(uint8_t byte) {
  if (this->len_ == 0) {
    if (byte == FRAME_START)
      this->buf_[this->len_++] = byte;
    return NONE;
  }
  this->buf_[this->len_++] = byte;
  if (this->len_ == 2) {
    // <len> covers type, payload, two CRC bytes and the end byte.
    if (byte < 4 || byte + 2u > MAX_FRAME)
      return this->resync_(BAD_FRAME);
    return NONE;
  }
  size_t expected = this->buf_[1] + 2u;
  if (this->len_ < expected)
    return NONE;
  if (this->buf_[expected - 1] != FRAME_END)
    return this->resync_(BAD_FRAME);
  uint16_t crc = crc16_modbus(this->buf_ + 1, expected - 4);
  if (this->buf_[expected - 3] != (crc >> 8) || this->buf_[expected - 2] != (crc & 0xFF))
    return this->resync_(BAD_CRC);
  std::memcpy(this->frame_, this->buf_, expected);
  this->frame_len_ = expected;
  this->len_ = 0;
  return FRAME;
}

FrameParser::Result FrameParser::resync_(Result reason) {
  // The bytes after the false start may hold the beginning of a real frame:
  // replay them from the next start byte on.
  uint8_t pending[MAX_FRAME];
  size_t pending_len = 0;
  for (size_t i = 1; i < this->len_; i++) {
    if (pending_len == 0 && this->buf_[i] != FRAME_START)
      continue;
    pending[pending_len++] = this->buf_[i];
  }
  this->len_ = 0;
  Result result = reason;
  for (size_t i = 0; i < pending_len; i++) {
    if (this->feed_one_(pending[i]) == FRAME)
      result = FRAME;
  }
  return result;
}

char segment_char(uint8_t seg) {
  switch (seg & 0x7F) {
    case 0x00: return ' ';
    case 0x3F: return '0';
    case 0x06: return '1';
    case 0x5B: return '2';
    case 0x4F: return '3';
    case 0x66: return '4';
    case 0x6D: return '5';
    case 0x7D: return '6';
    case 0x07:
    case 0x27: return '7';
    case 0x7F: return '8';
    case 0x6F: return '9';
    case 0x40: return '-';
    case 0x08: return '_';
    case 0x09:
    case 0x48: return '=';
    case 0x77: return 'A';
    case 0x7C: return 'b';
    case 0x39: return 'C';
    case 0x58: return 'c';
    case 0x5E: return 'd';
    case 0x79: return 'E';
    case 0x71: return 'F';
    case 0x3D: return 'G';
    case 0x76: return 'H';
    case 0x74: return 'h';
    case 0x1E: return 'J';
    case 0x38: return 'L';
    case 0x37: return 'N';
    case 0x54: return 'n';
    case 0x5C: return 'o';
    case 0x73: return 'P';
    case 0x67: return 'q';
    case 0x50: return 'r';
    case 0x31: return 'R';
    case 0x78: return 't';
    case 0x3E: return 'U';
    case 0x1C: return 'u';
    case 0x6E: return 'Y';
    default: return '?';
  }
}

static bool is_digit(char c) { return c >= '0' && c <= '9'; }

Display decode_display(const uint8_t seg[3]) {
  Display d{};
  char c[3];
  for (int i = 0; i < 3; i++)
    c[i] = segment_char(seg[i]);

  d.blank = (seg[0] | seg[1] | seg[2]) == 0;

  bool leading_blank = c[0] == ' ' && (seg[0] & 0x80) == 0;
  bool digits = (is_digit(c[0]) || leading_blank) && is_digit(c[1]) && is_digit(c[2]);
  bool dp_ok = (seg[0] & 0x80) == 0 && (seg[2] & 0x80) == 0;
  if (digits && dp_ok) {
    int v = (leading_blank ? 0 : (c[0] - '0') * 100) + (c[1] - '0') * 10 + (c[2] - '0');
    d.numeric = true;
    d.value = (seg[1] & 0x80) ? v / 10.0f : static_cast<float>(v);
  } else {
    // In words a 5 is an S ("S-", "ASr", "rSt"); in error codes ("E05") it stays a 5.
    for (int i = 0; i < 3; i++) {
      if (c[i] != '5')
        continue;
      bool letter_left = i > 0 && !is_digit(c[i - 1]) && c[i - 1] != ' ';
      bool letter_right = i < 2 && !is_digit(c[i + 1]) && c[i + 1] != ' ';
      if (letter_left || letter_right || (i == 0 && c[1] == ' '))
        c[i] = 'S';
    }
  }

  size_t n = 0;
  for (int i = 0; i < 3; i++) {
    d.text[n++] = c[i];
    if (seg[i] & 0x80)
      d.text[n++] = '.';
  }
  d.text[n] = '\0';
  // Trim the dark digits at either end.
  while (n > 0 && d.text[n - 1] == ' ')
    d.text[--n] = '\0';
  size_t start = 0;
  while (d.text[start] == ' ')
    start++;
  if (start > 0)
    std::memmove(d.text, d.text + start, n - start + 1);
  return d;
}

}  // namespace proto
}  // namespace loctek_desk
}  // namespace esphome
