#pragma once

// Closed-loop height control for a LoctekMotion desk that only accepts key presses.
//
// The control box ramps up softly when a key is pressed and ramps down softly
// when it is released. So to land on a target the controller holds the key and
// releases it early, when the predicted coast distance would carry the desk to
// the target, then lets the box stop on its own. The coast is learned per
// direction. After the desk settles, small leftover errors get a short
// correction press.
//
// Heights come from the box's 7-segment display: 0.1 cm steps below 100 cm,
// whole centimetres (rounded) from 100 cm up.
//
// No ESPHome dependencies, so it can be unit-tested on a PC.

#include <cstdint>

namespace esphome {
namespace loctek_desk {
namespace motion {

enum class Phase : uint8_t {
  IDLE,      // standing still, nothing to do
  EXTERNAL,  // moving, but not because of us (handset or a preset run by the box)
  TAP,       // a short key press (to cancel a preset run, or to wake the display)
  WAIT,      // waiting for the desk to stand still before driving or finishing
  DRIVE,     // holding a direction key towards the target
  COAST,     // key released; the box is ramping down
};

enum class Outcome : uint8_t {
  NONE,
  REACHED,    // within tolerance of the target
  NEAR,       // stopped close to the target, corrections used up
  STOPPED,    // stop() was requested
  LIMIT,      // the desk stopped moving at one of its limits
  STALLED,    // no movement while a key was held
  NO_HEIGHT,  // no height readings from the box
  TIMEOUT,    // took too long
  GUARD,      // stopped motion that went beyond the configured limits
  COLLISION,  // the box backed off while we drove (its anti-collision tripped)
};

const char *phase_name(Phase p);
const char *outcome_name(Outcome o);

struct Config {
  float min_height{70.0f};
  float max_height{115.0f};
  float fine_tolerance{0.3f};     // allowed final error below 100 cm
  float coarse_tolerance{0.5f};   // allowed final error from 100 cm (display shows whole cm)
  float correct_fine{0.6f};       // a correction press only for errors at least this big
  float correct_coarse{0.9f};     // the same from 100 cm: the display is a whole cm off
  // After a release the box keeps its speed for reaction_s, then ramps down
  // over a roughly fixed time, so the coast grows about linearly with speed
  // (measured: ~2.4 cm from 7.4 cm/s, ~1.3 cm from 3.3 cm/s).
  float reaction_s{0.2f};
  float ramp_down_s{0.3f};
  float max_speed{7.5f};          // cm/s at full speed
  float accel{6.5f};              // cm/s^2 while the box ramps up
  float start_delay_s{0.2f};      // from pressing a key until the desk moves
  // Short moves and corrections are timed presses: from standstill a press of
  // T seconds moves the desk about gain * (T - delay)^2 cm, soft start and
  // coast included. Learned per direction; measured ~11 up and ~17 down.
  float short_move{2.0f};         // moves shorter than this (cm) are timed presses
  float short_move_coarse{4.0f};  // the same from 100 cm, where the whole-cm display can't steer
  float correction_delay_s{0.15f};
  float initial_gain_up{11.0f};
  float initial_gain_down{16.0f};
  uint32_t max_correction_ms{900};
  float initial_scale_up{0.93f};   // learned coast factor, starting value
  float initial_scale_down{1.0f};
  uint32_t max_drive_ms{30000};
  uint32_t start_timeout_ms{2000};  // first height change after pressing a key
  uint32_t stall_ms{1200};          // no height change while a key is held
  uint32_t stale_ms{800};           // no height frame at all while a key is held
  uint32_t settle_ms{600};          // no change for this long: standing still (0.1 cm display)
  uint32_t settle_coarse_ms{1300};  // the same with the whole-cm display
  uint32_t wait_timeout_ms{20000};  // waiting for someone else's motion to end
  uint32_t tap_ms{120};
  uint32_t min_press_ms{100};  // a press shorter than this may not register (and cancel a preset run)
  uint8_t max_corrections{2};
  // Guard against the box running past the limits (e.g. its own limits were lost
  // in a reset) while someone else moves the desk:
  float guard_margin{0.5f};        // past the limit by this much: stop it
  float guard_speed{4.5f};         // the last cm to the upper limit this fast: the box isn't slowing for it
                                   // (it took 359 ms, ~2.8 cm/s, on the real desk; full speed is ~7.4)
  float suspect_guard_band{10.0f};  // limits suspect: stop upward motion this far below the limit
  float suspect_margin{1.5f};       // limits suspect: our own moves stop this far below max_height
  // Creeping (for setting the box's limits): short presses, stopping as soon as
  // the display reaches the target, so it overshoots by one step at most. The
  // press starts short and grows only while the desk barely moves (very short
  // presses are hard to predict; near the mechanical ends that matters).
  uint32_t creep_press_ms{150};
  uint32_t creep_press_max_ms{350};
  uint32_t creep_press_max_coarse_ms{300};  // from 100 cm, where a step is invisible until a whole cm
  uint8_t max_creep_steps{80};
};

class MotionController {
 public:
  void set_config(const Config &config);
  const Config &config() const { return this->cfg_; }

  // Learned coast factors and correction gains (index 0 up, 1 down), to
  // persist across reboots.
  void set_scales(float up, float down);
  float scale_up() const { return this->scale_[0]; }
  float scale_down() const { return this->scale_[1]; }
  void set_correction_gains(float up, float down);
  float correction_gain_up() const { return this->gain_[0]; }
  float correction_gain_down() const { return this->gain_[1]; }
  bool take_learned();

  // A height the box displayed. Call for every display frame, changed or not.
  void height_sample(uint32_t now, float shown);
  // A height remembered from before a reboot; used until the box reports one.
  void restore_height(float shown);

  // Whether the box's own height limits may be gone. Set by the guard when it
  // had to stop the desk, or from outside (e.g. the display showed a reset).
  void set_limits_suspect(bool suspect) { this->limits_suspect_ = suspect; }
  bool limits_suspect() const { return this->limits_suspect_; }

  void go_to(uint32_t now, float target);
  // Small steps towards the target until the display reaches it; never past it
  // by more than one step, and never the other way.
  void creep_to(uint32_t now, float target);
  void stop(uint32_t now);
  // Call often (every loop). Returns the key to hold: +1 up, -1 down, 0 none.
  int8_t update(uint32_t now);

  Phase phase() const { return this->phase_; }
  bool busy() const { return this->phase_ != Phase::IDLE; }
  bool has_target() const { return this->has_target_; }
  float target() const { return this->target_; }
  bool has_height() const { return this->has_height_; }
  bool height_live() const { return this->has_height_ && !this->assumed_; }
  float shown() const { return this->shown_; }
  float estimate(uint32_t now) const;
  float speed(uint32_t now) const;  // signed cm/s
  int8_t direction(uint32_t now) const;
  bool moving(uint32_t now) const;
  // The result of the last finished command, once.
  Outcome take_outcome();

  // The coast distance the model predicts for a release at `speed` cm/s, when the
  // box will have reached `speed_at_ramp` by the time it starts ramping down.
  float predicted_coast(int8_t dir, float speed, float speed_at_ramp) const;

 protected:
  float unit_coast_(float speed, float speed_at_ramp) const;
  float speed_at_ramp_(uint32_t now, float speed) const;
  int8_t begin_drive_(uint32_t now);
  void start_command_(uint32_t now);
  void start_timed_(uint32_t now, float distance);
  void start_press_(uint32_t now, uint32_t ms);
  void release_(uint32_t now, Outcome outcome);
  void start_tap_(uint32_t now, int8_t dir, Outcome outcome);
  void finish_(Outcome outcome);
  void learn_();
  bool within_tolerance_(float shown, float target) const;
  uint32_t settle_time_() const;

  Config cfg_{};
  float scale_[2]{0.8f, 0.85f};
  float gain_[2]{10.0f, 10.0f};
  bool learned_{false};

  // Height tracking.
  bool has_height_{false};
  bool assumed_{false};
  float shown_{0};
  uint32_t last_frame_ms_{0};
  uint32_t change_ms_{0};
  float pos_at_change_{0};
  float speed_{0};
  float last_step_speed_{0};
  int8_t last_step_dir_{0};
  static constexpr int HISTORY = 8;
  uint32_t hist_ms_[HISTORY]{};
  float hist_pos_[HISTORY]{};
  int hist_len_{0};

  // Command state.
  Phase phase_{Phase::IDLE};
  bool has_target_{false};
  float target_{0};
  uint8_t presses_{0};  // key presses for the current target (the first plus corrections)
  float last_error_{0};
  bool creep_{false};
  uint32_t creep_ms_{150};
  int8_t drive_dir_{0};
  uint32_t drive_start_ms_{0};
  uint32_t phase_since_ms_{0};
  uint32_t wait_until_ms_{0};
  int8_t tap_dir_{0};
  uint32_t tap_until_ms_{0};
  bool woke_display_{false};
  Outcome pending_{Outcome::NONE};
  Outcome outcome_{Outcome::NONE};
  int8_t external_dir_{0};
  bool limits_suspect_{false};

  // A timed correction press in progress.
  bool timed_{false};
  uint32_t timed_until_ms_{0};
  float timed_s_{0};
  float timed_from_{0};

  // The last release, for learning.
  bool release_learnable_{false};
  bool release_timed_{false};
  int8_t release_dir_{0};
  float release_pos_{0};
  float release_unit_{0};  // unit_coast_() at the release
};

}  // namespace motion
}  // namespace loctek_desk
}  // namespace esphome
