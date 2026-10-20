// Motion controller tests against a simulated desk.
//
// The simulated desk follows what the real one did on the serial port
// (CB80M2B control box, 2026-10-20): ~0.15 s before it starts, ~1.2 s soft
// start to ~7.4 cm/s, after a release it keeps its speed ~0.2 s and then ramps
// down; display frames every 50-70 ms while the display is awake (10 s after
// the last key), 0.1 cm steps below 100 cm and rounded whole cm from 100 cm.
#include "../components/loctek_desk/motion.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <utility>

using namespace esphome::loctek_desk::motion;

static int failures = 0;
static bool trace = false;
#define CHECK(cond)                                                  \
  do {                                                               \
    if (!(cond)) {                                                   \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);    \
      failures++;                                                    \
    }                                                                \
  } while (0)
#define CHECK_NEAR(a, b, tol)                                                                      \
  do {                                                                                             \
    double _a = (a), _b = (b);                                                                     \
    if (std::fabs(_a - _b) > (tol)) {                                                              \
      std::printf("FAIL %s:%d: %s = %.3f, want %.3f +- %.3f\n", __FILE__, __LINE__, #a, _a, _b,   \
                  (double) (tol));                                                                 \
      failures++;                                                                                  \
    }                                                                                              \
  } while (0)

// Tuned so a release at full speed coasts ~2.4 cm, as measured.
struct Plant {
  double pos{80};
  double v{0};
  double vmax{7.4};
  double accel{8.0};
  double jerk_time{0.1};  // the ramp-up starts gently
  double ramp_down{0.3};  // after the reaction time it ramps down over this long
  double ramp_decel{0};   // set at each release: speed / ramp_down
  double preset_decel{20};  // how the box itself slows down at the end of a preset run
  double reaction{0.12};
  double press_delay{0.2};
  double lo{70.0}, hi{115.0};  // the control box's own limits
  double limit_decel{11};      // it brakes over the last ~2.5 cm before a limit (measured: the steps
                               // 112-113-114-115 took 105, 184 and 359 ms)
  double limit_v{1e9};
  bool blocked{false};
  // Anti-collision: hitting something stops the desk and backs it off ~1 cm,
  // and the box ignores the key until it is released.
  double obstacle_up{1e9}, obstacle_down{-1e9};
  bool collided{false};
  double backoff_left{0};
  int8_t backoff_dir{0};
  int8_t key{0};      // from the ESP
  int8_t handset{0};  // someone holding a handset key
  double pressed_for{0};
  double released_for{1e9};
  // A preset run by the box itself (no key held).
  bool preset{false};
  double preset_target{0};
  bool ignore_key{false};

  void start_preset(double target) {
    preset = true;
    preset_target = target;
  }

  void step(double dt) {
    int8_t esp_key = key;
    int8_t key = esp_key != 0 ? esp_key : handset;
    // Any key cancels a preset run: the box stops within ~1 cm and then ignores
    // the key until it is released (measured on the CB80M2B).
    if (key != 0 && preset) {
      preset = false;
      ignore_key = true;
    }
    if (ignore_key) {
      // The cancel stop runs to the end whatever the keys do.
      double dv = 50 * dt;
      v = std::fabs(v) <= dv ? 0 : v - (v > 0 ? dv : -dv);
      pos += v * dt;
      if (key == 0 && v == 0)
        ignore_key = false;
      return;
    }
    if (blocked) {
      v = 0;
      return;
    }
    if (!collided && ((v > 0 && pos >= obstacle_up) || (v < 0 && pos <= obstacle_down))) {
      collided = true;
      backoff_dir = v > 0 ? -1 : 1;
      backoff_left = 1.0;
      preset = false;
    }
    if (collided) {
      v = backoff_left > 0 ? backoff_dir * 3.0 : 0;
      backoff_left -= 3.0 * dt;
      pos += v * dt;
      if (backoff_left <= 0 && key == 0)
        collided = false;
      return;
    }
    if (key != 0) {
      released_for = 0;
      pressed_for += dt;
      if (v * key < 0)
        v = 0;
      if (pressed_for > press_delay) {
        double ramp = std::min(1.0, (pressed_for - press_delay) / jerk_time);
        v += key * accel * ramp * dt;
        if (std::fabs(v) > vmax)
          v = key * vmax;
      }
    } else if (preset) {
      int8_t dir = preset_target > pos ? 1 : -1;
      double remaining = std::fabs(preset_target - pos);
      double stop_dist = v * v / (2 * preset_decel) + std::fabs(v) * dt;
      bool heading_there = v == 0 || (v > 0) == (dir > 0);
      if (!heading_there || remaining <= stop_dist) {
        double dv = preset_decel * dt;
        v = std::fabs(v) <= dv ? 0 : v - (v > 0 ? dv : -dv);
        if (v == 0)
          preset = false;
      } else {
        v += dir * accel * dt;
        if (std::fabs(v) > vmax)
          v = dir * vmax;
      }
    } else {
      pressed_for = 0;
      released_for += dt;
      if (released_for <= dt)
        ramp_decel = std::fabs(v) / ramp_down;
      if (v != 0 && released_for > reaction) {
        double dv = std::max(ramp_decel, 1.0) * dt;
        v = std::fabs(v) <= dv ? 0 : v - (v > 0 ? dv : -dv);
      }
    }
    // Slow down for the limits, whatever key is held.
    if (v > 0 && hi - pos <= v * v / (2 * limit_decel) + v * dt) {
      limit_v = std::max(0.3, std::min(v, limit_v) - limit_decel * dt);
      v = limit_v;
    } else if (v < 0 && pos - lo <= v * v / (2 * limit_decel) - v * dt) {
      limit_v = std::max(0.3, std::min(-v, limit_v) - limit_decel * dt);
      v = -limit_v;
    } else {
      limit_v = 1e9;
    }
    pos += v * dt;
    if (pos >= hi && v > 0) {
      pos = hi;
      v = 0;
      preset = false;
    }
    if (pos <= lo && v < 0) {
      pos = lo;
      v = 0;
      preset = false;
    }
  }

  double shown() const {
    if (pos >= 99.95)
      return std::floor(pos + 0.5);
    return std::round(pos * 10) / 10;
  }
};

struct Sim {
  Plant plant;
  MotionController mc;
  uint32_t now{100000};
  uint32_t next_frame{0};
  uint32_t display_awake_until{0};
  bool frames_enabled{true};
  bool alt{false};
  std::deque<std::pair<uint32_t, int8_t>> wire;  // key frames on their way to the box
  int8_t out{0};
  int presses{0};
  bool direct_reversal{false};
  uint32_t last_release_ms{0};
  double max_pos{0}, min_pos{1000};

  explicit Sim(double start, Config cfg = Config{}) {
    plant.pos = start;
    mc.set_config(cfg);
    // The display is awake at the start, so the controller knows the height.
    display_awake_until = now + 10000;
    run(300);
  }

  void tick() {
    now += 10;
    if (plant.key != 0 || plant.v != 0)
      display_awake_until = now + 10000;
    if (frames_enabled && now < display_awake_until && now >= next_frame) {
      mc.height_sample(now, static_cast<float>(plant.shown()));
      next_frame = now + (alt ? 50 : 70);
      alt = !alt;
    }
    Phase before = mc.phase();
    int8_t k = mc.update(now);
    if (trace && (k != out || mc.phase() != before))
      std::printf("  t=%6u pos=%7.2f shown=%6.1f v=%5.2f est=%7.2f phase=%s key=%d tgt=%.1f\n", now - 100000,
                  plant.pos, plant.shown(), plant.v, mc.estimate(now), phase_name(mc.phase()), k, mc.target());
    if (k != out) {
      if (k != 0 && out != 0)
        direct_reversal = true;
      if (k != 0)
        presses++;
      else
        last_release_ms = now;
      out = k;
    }
    // Key frames go out on the box's polls, up to ~40 ms later.
    wire.emplace_back(now + 40, k);
    while (!wire.empty() && wire.front().first <= now) {
      plant.key = wire.front().second;
      wire.pop_front();
    }
    plant.step(0.010);
    max_pos = std::max(max_pos, plant.pos);
    min_pos = std::min(min_pos, plant.pos);
  }

  void run(uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += 10)
      tick();
  }

  // Runs until the controller is idle (and stays idle) or the time runs out.
  Outcome run_until_idle(uint32_t max_ms = 60000) {
    Outcome o = Outcome::NONE;
    for (uint32_t t = 0; t < max_ms; t += 10) {
      tick();
      Outcome got = mc.take_outcome();
      if (got != Outcome::NONE)
        o = got;
      if (o != Outcome::NONE && !mc.busy())
        break;
    }
    run(200);
    return o;
  }
};

static void test_up_to_target() {
  Sim s(73.0);
  s.mc.go_to(s.now, 90.0f);
  Outcome o = s.run_until_idle();
  CHECK(o == Outcome::REACHED);
  CHECK_NEAR(s.plant.pos, 90.0, 0.35);
  CHECK(!s.direct_reversal);
  CHECK(s.presses <= 2);
}

static void test_down_to_target() {
  Sim s(98.0);
  s.mc.go_to(s.now, 75.4f);
  Outcome o = s.run_until_idle();
  CHECK(o == Outcome::REACHED);
  CHECK_NEAR(s.plant.pos, 75.4, 0.3);
  CHECK(!s.direct_reversal);
}

static void test_coarse_display_target() {
  Sim s(80.0);
  s.mc.go_to(s.now, 108.0f);
  Outcome o = s.run_until_idle();
  CHECK(o == Outcome::REACHED);
  CHECK(s.plant.shown() == 108.0);
}

static void test_never_above_max_even_without_box_limit() {
  Sim s(85.0);
  s.plant.hi = 125.0;  // the box lost its own upper limit
  s.mc.go_to(s.now, 130.0f);
  Outcome o = s.run_until_idle();
  CHECK(o == Outcome::REACHED);
  CHECK(s.mc.target() == 115.0f);
  CHECK(s.max_pos <= 115.3);
  CHECK(s.max_pos >= 114.4);
}

static void test_never_below_min() {
  Sim s(80.0);
  s.plant.lo = 60.0;
  s.mc.go_to(s.now, 50.0f);
  s.run_until_idle();
  CHECK(s.min_pos >= 69.7);
}

static void test_short_move() {
  Sim s(80.0);
  s.mc.go_to(s.now, 80.8f);
  Outcome o = s.run_until_idle();
  CHECK(o == Outcome::REACHED);
  CHECK_NEAR(s.plant.pos, 80.8, 0.3);
}

static void test_already_there() {
  Sim s(80.0);
  s.mc.go_to(s.now, 80.1f);
  Outcome o = s.run_until_idle();
  CHECK(o == Outcome::REACHED);
  CHECK(s.presses == 0);
}

static void test_retarget_reverse_without_jerk() {
  Sim s(75.0);
  s.mc.go_to(s.now, 100.0f);
  for (int i = 0; i < 1000 && s.plant.pos < 85.0; i++)
    s.tick();
  s.mc.go_to(s.now, 78.0f);
  Outcome o = s.run_until_idle();
  CHECK(o == Outcome::REACHED);
  CHECK(!s.direct_reversal);
  CHECK_NEAR(s.plant.pos, 78.0, 0.3);
}

static void test_retarget_same_direction() {
  Sim s(75.0);
  s.mc.go_to(s.now, 85.0f);
  s.run(1500);
  s.mc.go_to(s.now, 95.0f);
  Outcome o = s.run_until_idle();
  CHECK(o == Outcome::REACHED);
  CHECK_NEAR(s.plant.pos, 95.0, 0.3);
  CHECK(s.presses <= 2);
}

static void test_stop_releases_at_once() {
  Sim s(75.0);
  s.mc.go_to(s.now, 110.0f);
  s.run(1500);
  CHECK(s.out == 1);
  uint32_t asked = s.now;
  s.mc.stop(s.now);
  s.tick();
  CHECK(s.out == 0);
  CHECK(s.last_release_ms - asked <= 10);
  Outcome o = s.run_until_idle();
  CHECK(o == Outcome::STOPPED);
  CHECK(!s.mc.busy());
}

static void test_no_frames_while_driving() {
  Config cfg;
  Sim s(75.0, cfg);
  s.mc.go_to(s.now, 110.0f);
  s.run(1000);
  s.frames_enabled = false;
  uint32_t cut = s.now;
  for (int i = 0; i < 300 && s.out != 0; i++)
    s.tick();
  CHECK(s.out == 0);
  CHECK(s.last_release_ms - cut <= cfg.stale_ms + 20);
  s.frames_enabled = true;
  Outcome o = s.run_until_idle();
  CHECK(o == Outcome::NO_HEIGHT);
}

static void test_stall() {
  Sim s(75.0);
  s.plant.blocked = true;
  s.mc.go_to(s.now, 90.0f);
  Outcome o = s.run_until_idle();
  CHECK(o == Outcome::STALLED);
  CHECK(s.out == 0);
}

static void test_box_limit_below_target() {
  Sim s(100.0);
  s.plant.hi = 110.0;  // the box stops earlier than the firmware's limit
  s.mc.go_to(s.now, 114.0f);
  Outcome o = s.run_until_idle();
  CHECK(o == Outcome::LIMIT);
  CHECK(s.out == 0);
}

static void test_collision_releases() {
  Sim s(85.0);
  s.plant.obstacle_up = 95.0;
  s.mc.go_to(s.now, 105.0f);
  Outcome o = s.run_until_idle();
  CHECK(o == Outcome::COLLISION);
  CHECK(s.out == 0);
  CHECK(s.plant.pos < 95.0);
  CHECK(s.presses == 1);
  // Downwards too, e.g. onto a raised chair.
  Sim d(95.0);
  d.plant.obstacle_down = 80.0;
  d.mc.go_to(d.now, 72.0f);
  o = d.run_until_idle();
  CHECK(o == Outcome::COLLISION);
  CHECK(d.plant.pos > 80.0);
  CHECK(d.presses == 1);
}

static void test_correction_does_not_ping_pong() {
  Sim s(75.0);
  s.plant.ramp_down = 0.55;  // coasts ~1 cm further than the model expects
  s.mc.go_to(s.now, 88.0f);
  Outcome o = s.run_until_idle();
  if (trace)
    std::printf("  -> pos %.2f presses %d gains %.1f %.1f\n", s.plant.pos, s.presses, s.mc.correction_gain_up(),
                s.mc.correction_gain_down());
  CHECK(o == Outcome::REACHED || o == Outcome::NEAR);
  CHECK(s.presses <= 3);
  CHECK(!s.direct_reversal);
  CHECK_NEAR(s.plant.pos, 88.0, 0.45);
}

static void test_learns_coast() {
  Sim s(75.0);
  s.plant.ramp_down = 0.75;  // coasts much further than the starting model assumes
  float targets[] = {95.0f, 76.0f, 94.0f, 77.0f, 93.0f, 78.0f, 92.0f, 79.0f};
  for (float t : targets) {
    s.mc.go_to(s.now, t);
    s.run_until_idle();
    if (trace)
      std::printf("  -> target %.1f pos %.2f scales %.3f %.3f\n", t, s.plant.pos, s.mc.scale_up(),
                  s.mc.scale_down());
  }
  CHECK(s.mc.take_learned());
  CHECK(s.mc.scale_up() > 1.0f);
  CHECK(s.mc.scale_down() > 1.0f);
  // After learning, a long move lands without corrections.
  s.presses = 0;
  s.mc.go_to(s.now, 96.0f);
  Outcome o = s.run_until_idle();
  CHECK(o == Outcome::REACHED);
  CHECK(s.presses == 1);
  CHECK_NEAR(s.plant.pos, 96.0, 0.35);
}

static void test_external_motion_is_seen() {
  Sim s(80.0);
  s.plant.start_preset(95.0);
  bool saw_external = false;
  for (int i = 0; i < 800; i++) {
    s.tick();
    if (s.mc.phase() == Phase::EXTERNAL)
      saw_external = true;
    if (trace && i % 50 == 0)
      std::printf("  i=%d pos=%.2f v=%.2f preset=%d shown=%.1f mv=%d spd=%.2f\n", i, s.plant.pos, s.plant.v,
                  s.plant.preset, s.plant.shown(), s.mc.moving(s.now), s.mc.speed(s.now));
  }
  CHECK(saw_external);
  CHECK(s.mc.phase() == Phase::IDLE);
  CHECK(s.out == 0);
  CHECK(s.presses == 0);
}

static void test_guard_stops_runaway_preset() {
  Sim s(100.0);
  s.plant.hi = 125.0;  // limits lost after a reset
  s.plant.start_preset(122.0);
  Outcome o = s.run_until_idle(20000);
  CHECK(o == Outcome::GUARD);
  CHECK(s.max_pos < 116.0);
  CHECK(s.mc.limits_suspect());
}

static void test_guard_leaves_box_limit_alone() {
  // The box's own limit at 115 works: someone holds Up on the handset until it stops.
  Sim s(100.0);
  s.plant.handset = 1;
  for (int i = 0; i < 600; i++) {
    s.tick();
    if (trace && s.plant.pos > 112.5 && i % 3 == 0)
      std::printf("  pos=%.2f v=%.2f shown=%.0f est=%.2f spd=%.2f\n", s.plant.pos, s.plant.v, s.plant.shown(),
                  s.mc.estimate(s.now), s.mc.speed(s.now));
    CHECK(s.out == 0);
    if (s.out != 0)
      break;
  }
  s.plant.handset = 0;
  s.run(3000);
  CHECK(s.mc.take_outcome() == Outcome::NONE);
  CHECK(!s.mc.limits_suspect());
  CHECK_NEAR(s.plant.pos, 115.0, 0.01);
}

static void test_guard_when_limits_suspect() {
  Sim s(90.0);
  s.plant.hi = 125.0;
  s.mc.set_limits_suspect(true);
  s.plant.start_preset(112.0);
  Outcome o = s.run_until_idle(20000);
  CHECK(o == Outcome::GUARD);
  CHECK(s.max_pos < 107.5);
  // Our own moves keep a margin below the configured limit while the box's
  // limits are suspect: a wrong prediction must not reach the shelf.
  s.mc.go_to(s.now, 115.0f);
  o = s.run_until_idle();
  CHECK(s.mc.target() == 113.5f);
  CHECK(o == Outcome::REACHED || o == Outcome::NEAR);
  CHECK(s.max_pos <= 114.6);
}

static void test_creep_to_top_without_box_limit() {
  // Setting the box's upper limit: creep to exactly the display reading 115.
  Sim s(108.0);
  s.plant.hi = 125.0;
  s.mc.set_limits_suspect(true);
  s.mc.go_to(s.now, 112.0f);
  s.run_until_idle();
  s.mc.creep_to(s.now, 115.0f);
  Outcome o = s.run_until_idle(120000);
  if (trace)
    std::printf("  -> pos %.2f max %.2f presses %d\n", s.plant.pos, s.max_pos, s.presses);
  CHECK(o == Outcome::REACHED);
  CHECK(s.plant.shown() == 115.0);
  CHECK(s.max_pos <= 115.3);
  CHECK(!s.direct_reversal);
}

static void test_short_move_near_top() {
  // The 2026-10-20 failure: 113 -> 115 with no box limit overshot to 116.
  Sim s(112.8);
  s.plant.hi = 125.0;
  s.mc.go_to(s.now, 115.0f);
  Outcome o = s.run_until_idle();
  if (trace)
    std::printf("  -> pos %.2f max %.2f presses %d\n", s.plant.pos, s.max_pos, s.presses);
  CHECK(o == Outcome::REACHED || o == Outcome::NEAR);
  CHECK(s.max_pos <= 115.5);
}

static void test_creep_down_to_bottom() {
  // Setting the lower limit with the box's limits cleared; the frame's
  // mechanical end is just below (the 2026-10-20 E01: a step hit it).
  Sim s(70.8);
  s.plant.lo = 69.5;
  s.mc.creep_to(s.now, 70.0f);
  Outcome o = s.run_until_idle(120000);
  if (trace)
    std::printf("  -> pos %.2f min %.2f presses %d\n", s.plant.pos, s.min_pos, s.presses);
  CHECK(o == Outcome::REACHED);
  CHECK(s.plant.shown() <= 70.0);
  CHECK(s.min_pos >= 69.75);
  // Creeping up again from below goes the other way only.
  s.mc.creep_to(s.now, 70.0f);
  o = s.run_until_idle(20000);
  CHECK(o == Outcome::REACHED);
}

static void test_stop_cancels_preset() {
  Sim s(80.0);
  s.plant.start_preset(110.0);
  s.run(1500);
  CHECK(s.mc.phase() == Phase::EXTERNAL);
  s.mc.stop(s.now);
  Outcome o = s.run_until_idle();
  CHECK(o == Outcome::STOPPED);
  CHECK(s.plant.pos < 100.0);
  CHECK(!s.plant.preset);
}

static void test_go_to_during_preset() {
  Sim s(80.0);
  s.plant.start_preset(110.0);
  s.run(1200);
  s.mc.go_to(s.now, 85.0f);
  Outcome o = s.run_until_idle();
  CHECK(o == Outcome::REACHED);
  CHECK_NEAR(s.plant.pos, 85.0, 0.35);
  CHECK(!s.direct_reversal);
}

static void test_go_to_during_preset_same_way() {
  // A preset run heading down past the new target: cancel it, then a fresh press.
  Sim s(110.0);
  s.plant.start_preset(72.0);
  for (int i = 0; i < 1000 && s.plant.pos > 103.0; i++)
    s.tick();
  s.mc.go_to(s.now, 92.0f);
  Outcome o = s.run_until_idle();
  CHECK(o == Outcome::REACHED);
  CHECK(s.presses == 2);  // the cancelling tap and the drive
  CHECK(!s.direct_reversal);
  CHECK(!s.plant.preset);
  CHECK_NEAR(s.plant.pos, 92.0, 0.35);
}

static void test_unknown_height_wakes_display() {
  MotionController probe;
  Sim s(80.0);
  // A fresh controller that never saw a frame, with the display asleep.
  s.mc = MotionController();
  s.mc.set_config(Config{});
  s.display_awake_until = 0;
  s.mc.go_to(s.now, 90.0f);
  Outcome o = s.run_until_idle();
  CHECK(o == Outcome::REACHED);
  CHECK_NEAR(s.plant.pos, 90.0, 0.35);
  (void) probe;
}

static void test_restored_height() {
  Sim s(80.0);
  s.mc = MotionController();
  s.mc.set_config(Config{});
  s.mc.restore_height(80.0f);
  s.display_awake_until = 0;
  CHECK(s.mc.has_height());
  CHECK(!s.mc.height_live());
  s.mc.go_to(s.now, 92.0f);
  Outcome o = s.run_until_idle();
  CHECK(o == Outcome::REACHED);
  CHECK_NEAR(s.plant.pos, 92.0, 0.3);
}

static void test_idle_without_frames_stays_idle() {
  Sim s(80.0);
  s.display_awake_until = s.now;  // display goes to sleep
  s.run(30000);
  CHECK(s.mc.phase() == Phase::IDLE);
  CHECK(s.presses == 0);
}

#include <cstring>
#include <map>
#include <string>

int main(int argc, char **argv) {
  std::map<std::string, void (*)()> named = {
      {"up", test_up_to_target},          {"external", test_external_motion_is_seen},
      {"unknown", test_unknown_height_wakes_display}, {"learn", test_learns_coast},
      {"guard", test_guard_stops_runaway_preset},     {"preset_goto", test_go_to_during_preset},
      {"short", test_short_move},          {"down", test_down_to_target},
      {"limit", test_guard_leaves_box_limit_alone},
      {"correct", test_correction_does_not_ping_pong},
      {"creep", test_creep_to_top_without_box_limit},
      {"neartop", test_short_move_near_top},
      {"creepdown", test_creep_down_to_bottom}};
  if (argc > 1) {
    trace = true;
    named[argv[1]]();
    return failures != 0;
  }
  test_up_to_target();
  test_down_to_target();
  test_coarse_display_target();
  test_never_above_max_even_without_box_limit();
  test_never_below_min();
  test_short_move();
  test_already_there();
  test_retarget_reverse_without_jerk();
  test_retarget_same_direction();
  test_stop_releases_at_once();
  test_no_frames_while_driving();
  test_stall();
  test_box_limit_below_target();
  test_collision_releases();
  test_correction_does_not_ping_pong();
  test_learns_coast();
  test_external_motion_is_seen();
  test_guard_stops_runaway_preset();
  test_guard_leaves_box_limit_alone();
  test_guard_when_limits_suspect();
  test_creep_to_top_without_box_limit();
  test_short_move_near_top();
  test_creep_down_to_bottom();
  test_stop_cancels_preset();
  test_go_to_during_preset();
  test_go_to_during_preset_same_way();
  test_unknown_height_wakes_display();
  test_restored_height();
  test_idle_without_frames_stays_idle();
  if (failures == 0) {
    std::printf("all motion tests passed\n");
    return 0;
  }
  std::printf("%d motion failure(s)\n", failures);
  return 1;
}
