// Host-side tests for protocol.cpp. Build and run with tests/run.sh.
#include "../components/loctek_desk/protocol.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace esphome::loctek_desk::proto;

static int failures = 0;
#define CHECK(cond)                                                     \
  do {                                                                  \
    if (!(cond)) {                                                      \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);       \
      failures++;                                                       \
    }                                                                   \
  } while (0)

struct Fed {
  std::vector<std::vector<uint8_t>> frames;
  int bad_crc = 0;
  int bad_frame = 0;
};

static Fed feed_all(FrameParser &p, const std::vector<uint8_t> &bytes) {
  Fed out;
  for (uint8_t b : bytes) {
    switch (p.feed(b)) {
      case FrameParser::FRAME:
        out.frames.emplace_back(p.frame(), p.frame() + p.size());
        break;
      case FrameParser::BAD_CRC:
        out.bad_crc++;
        break;
      case FrameParser::BAD_FRAME:
        out.bad_frame++;
        break;
      default:
        break;
    }
  }
  return out;
}

static void test_crc() {
  const uint8_t wake[] = {0x06, 0x02, 0x00, 0x00};
  CHECK(crc16_modbus(wake, 4) == 0x6CA1);
  const uint8_t poll[] = {0x04, 0x11};
  CHECK(crc16_modbus(poll, 2) == 0x7CC3);
  const uint8_t sleep[] = {0x04, 0x13};
  CHECK(crc16_modbus(sleep, 2) == 0xBD42);
}

static void test_key_frames() {
  uint8_t f[8];
  CHECK(build_key_frame(KEY_UP, f) == 8);
  const uint8_t up[] = {0x9B, 0x06, 0x02, 0x01, 0x00, 0xFC, 0xA0, 0x9D};
  CHECK(std::memcmp(f, up, 8) == 0);
  build_key_frame(KEY_DOWN, f);
  const uint8_t down[] = {0x9B, 0x06, 0x02, 0x02, 0x00, 0x0C, 0xA0, 0x9D};
  CHECK(std::memcmp(f, down, 8) == 0);
  build_key_frame(KEY_P4, f);
  const uint8_t p4[] = {0x9B, 0x06, 0x02, 0x00, 0x01, 0xAC, 0x60, 0x9D};
  CHECK(std::memcmp(f, p4, 8) == 0);
  build_key_frame(KEY_M, f);
  const uint8_t m[] = {0x9B, 0x06, 0x02, 0x20, 0x00, 0xAC, 0xB8, 0x9D};
  CHECK(std::memcmp(f, m, 8) == 0);
  build_key_frame(KEY_NONE, f);
  const uint8_t none[] = {0x9B, 0x06, 0x02, 0x00, 0x00, 0x6C, 0xA1, 0x9D};
  CHECK(std::memcmp(f, none, 8) == 0);
}

static void test_parser_idle_and_height() {
  FrameParser p;
  auto r = feed_all(p, {0x9B, 0x04, 0x11, 0x7C, 0xC3, 0x9D, 0x9B, 0x04, 0x13, 0xBD, 0x42, 0x9D,
                        0x9B, 0x07, 0x12, 0x07, 0xED, 0x3F, 0x39, 0x28, 0x9D});
  CHECK(r.frames.size() == 3);
  CHECK(r.bad_crc == 0 && r.bad_frame == 0);
  CHECK(r.frames.size() == 3 && r.frames[0][2] == 0x11);
  CHECK(r.frames.size() == 3 && r.frames[1][2] == 0x13);
  CHECK(r.frames.size() == 3 && r.frames[2][2] == 0x12 && r.frames[2].size() == 9);
}

static void test_parser_resync() {
  FrameParser p;
  // Leading garbage, a frame with a broken CRC that contains 9B, then good frames.
  auto r = feed_all(p, {0x00, 0x55, 0x9D, 0x9B, 0x04, 0x11, 0x7C, 0x00, 0x9D, 0x9B, 0x04, 0x11, 0x7C, 0xC3,
                        0x9D, 0x9B, 0x07, 0x12, 0x07, 0xCF, 0x6D, 0x64, 0xB1, 0x9D});
  CHECK(r.bad_crc == 1);
  CHECK(r.frames.size() == 2);
  CHECK(r.frames.size() == 2 && r.frames[1][2] == 0x12);
  // A frame cut short by a new start byte: the parser must still find the next frame.
  FrameParser q;
  auto s = feed_all(q, {0x9B, 0x07, 0x12, 0x07, 0x9B, 0x04, 0x11, 0x7C, 0xC3, 0x9D});
  CHECK(s.frames.size() == 1 && s.frames[0][2] == 0x11);
  // Implausible length byte.
  FrameParser t;
  auto u = feed_all(t, {0x9B, 0xF0, 0x9B, 0x04, 0x13, 0xBD, 0x42, 0x9D});
  CHECK(u.frames.size() == 1 && u.frames[0][2] == 0x13);
}

static bool feq(float a, float b) { return std::fabs(a - b) < 0.001f; }

static void test_display() {
  const uint8_t h715[] = {0x07, 0x86, 0x6D};  // 7 1. 5
  Display d = decode_display(h715);
  CHECK(d.numeric && feq(d.value, 71.5f));
  CHECK(std::strcmp(d.text, "71.5") == 0);

  const uint8_t h750[] = {0x07, 0xED, 0x3F};  // 7 5. 0
  d = decode_display(h750);
  CHECK(d.numeric && feq(d.value, 75.0f));

  const uint8_t h100[] = {0x06, 0x3F, 0x3F};
  d = decode_display(h100);
  CHECK(d.numeric && feq(d.value, 100.0f));
  CHECK(std::strcmp(d.text, "100") == 0);

  const uint8_t h115[] = {0x06, 0x06, 0x6D};
  d = decode_display(h115);
  CHECK(d.numeric && feq(d.value, 115.0f));

  const uint8_t loc[] = {0x38, 0x5C, 0x39};
  d = decode_display(loc);
  CHECK(!d.numeric && !d.blank);
  CHECK(std::strcmp(d.text, "LoC") == 0);

  const uint8_t e01[] = {0x79, 0x3F, 0x06};
  d = decode_display(e01);
  CHECK(!d.numeric);
  CHECK(std::strcmp(d.text, "E01") == 0);

  const uint8_t save[] = {0x6D, 0x40, 0x00};
  d = decode_display(save);
  CHECK(!d.numeric);
  CHECK(std::strcmp(d.text, "S-") == 0);

  const uint8_t dashes[] = {0x40, 0x40, 0x40};
  d = decode_display(dashes);
  CHECK(!d.numeric);
  CHECK(std::strcmp(d.text, "---") == 0);

  const uint8_t blank[] = {0x00, 0x00, 0x00};
  d = decode_display(blank);
  CHECK(d.blank && !d.numeric);
  CHECK(std::strcmp(d.text, "") == 0);

  const uint8_t unknown[] = {0x07, 0x2A, 0x6D};
  d = decode_display(unknown);
  CHECK(!d.numeric);
}

int main() {
  test_crc();
  test_key_frames();
  test_parser_idle_and_height();
  test_parser_resync();
  test_display();
  if (failures == 0) {
    std::printf("all tests passed\n");
    return 0;
  }
  std::printf("%d failure(s)\n", failures);
  return 1;
}
