#include "motion.h"

#include <algorithm>
#include <cmath>

namespace esphome {
namespace loctek_desk {
namespace motion {

const char *phase_name(Phase p) {
  switch (p) {
    case Phase::IDLE: return "idle";
    case Phase::EXTERNAL: return "external";
    case Phase::TAP: return "tap";
    case Phase::WAIT: return "wait";
    case Phase::DRIVE: return "drive";
    case Phase::COAST: return "coast";
  }
  return "?";
}

const char *outcome_name(Outcome o) {
  switch (o) {
    case Outcome::NONE: return "none";
    case Outcome::REACHED: return "reached";
    case Outcome::NEAR: return "near";
    case Outcome::STOPPED: return "stopped";
    case Outcome::LIMIT: return "limit";
    case Outcome::STALLED: return "stalled";
    case Outcome::NO_HEIGHT: return "no_height";
    case Outcome::TIMEOUT: return "timeout";
    case Outcome::GUARD: return "guard";
    case Outcome::COLLISION: return "collision";
  }
  return "?";
}

// The display shows 0.1 cm steps below 100 cm and rounded whole cm from there.
static bool coarse(float shown) { return shown >= 99.95f; }
static float band_low(float shown) {
  if (coarse(shown))
    return shown <= 100.0f ? 99.95f : shown - 0.5f;
  return shown - 0.05f;
}
static float band_high(float shown) { return coarse(shown) ? shown + 0.5f : shown + 0.05f; }
static float step_of(float shown) { return coarse(shown) ? 1.0f : 0.1f; }
static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }
static int8_t sign_of(float v) { return v > 0 ? 1 : (v < 0 ? -1 : 0); }

void MotionController::set_config(const Config &config) {
  this->cfg_ = config;
  this->scale_[0] = config.initial_scale_up;
  this->scale_[1] = config.initial_scale_down;
  this->gain_[0] = config.initial_gain_up;
  this->gain_[1] = config.initial_gain_down;
}

void MotionController::set_scales(float up, float down) {
  this->scale_[0] = clampf(up, 0.3f, 2.5f);
  this->scale_[1] = clampf(down, 0.3f, 2.5f);
}

void MotionController::set_correction_gains(float up, float down) {
  this->gain_[0] = clampf(up, 2.0f, 60.0f);
  this->gain_[1] = clampf(down, 2.0f, 60.0f);
}

bool MotionController::take_learned() {
  bool l = this->learned_;
  this->learned_ = false;
  return l;
}

Outcome MotionController::take_outcome() {
  Outcome o = this->outcome_;
  this->outcome_ = Outcome::NONE;
  return o;
}

// ---------------------------------------------------------------- height tracking

void MotionController::restore_height(float shown) {
  if (this->has_height_ && !this->assumed_)
    return;
  this->has_height_ = true;
  this->assumed_ = true;
  this->shown_ = shown;
  this->pos_at_change_ = shown;
  this->change_ms_ = 0;
  this->speed_ = 0;
  this->hist_len_ = 0;
}

void MotionController::height_sample(uint32_t now, float shown) {
  this->last_frame_ms_ = now;
  if (!this->has_height_ || this->assumed_) {
    // First live reading: a starting point, not a movement.
    this->has_height_ = true;
    this->assumed_ = false;
    this->shown_ = shown;
    this->pos_at_change_ = shown;
    this->change_ms_ = 0;
    this->speed_ = 0;
    this->hist_len_ = 0;
    return;
  }
  if (shown == this->shown_)
    return;

  int8_t dir = shown > this->shown_ ? 1 : -1;
  // The display just stepped, so the desk is near the edge of the new band.
  float pos = dir > 0 ? band_low(shown) : band_high(shown);

  // Speed: a least-squares line through the change events of the last 0.4 s
  // (the display steps are coarse, so one interval alone is noisy).
  float speed = dir * 0.5f;  // just started
  bool have_prev = this->hist_len_ > 0 && now - this->hist_ms_[this->hist_len_ - 1] < 1500;
  if (have_prev) {
    int j = this->hist_len_ - 1;
    while (j > 0 && now - this->hist_ms_[j - 1] <= 400)
      j--;
    // Points j..hist_len_-1 plus the current one.
    int n = this->hist_len_ - j + 1;
    float st = 0, sp = 0, stt = 0, stp = 0;
    for (int k = 0; k < n; k++) {
      float t = k < n - 1 ? -static_cast<float>(now - this->hist_ms_[j + k]) / 1000.0f : 0.0f;
      float p = k < n - 1 ? this->hist_pos_[j + k] : pos;
      st += t;
      sp += p;
      stt += t * t;
      stp += t * p;
    }
    float den = n * stt - st * st;
    if (den > 1e-6f)
      speed = (n * stp - st * sp) / den;
    if (sign_of(speed) != dir)
      speed = dir * 0.5f;
  }

  if (this->hist_len_ == HISTORY) {
    for (int i = 1; i < HISTORY; i++) {
      this->hist_ms_[i - 1] = this->hist_ms_[i];
      this->hist_pos_[i - 1] = this->hist_pos_[i];
    }
    this->hist_len_--;
  }
  this->hist_ms_[this->hist_len_] = now;
  this->hist_pos_[this->hist_len_] = pos;
  this->hist_len_++;

  // Speed over just the last display step: on the whole-cm display this is how
  // long the last centimetre took.
  this->last_step_speed_ = 0;
  if (this->hist_len_ >= 2) {
    uint32_t dt = now - this->hist_ms_[this->hist_len_ - 2];
    if (dt > 0)
      this->last_step_speed_ = (pos - this->hist_pos_[this->hist_len_ - 2]) * 1000.0f / dt;
  }

  this->shown_ = shown;
  this->pos_at_change_ = pos;
  this->change_ms_ = now;
  this->speed_ = speed;
  this->last_step_dir_ = dir;
}

uint32_t MotionController::settle_time_() const {
  return coarse(this->shown_) ? this->cfg_.settle_coarse_ms : this->cfg_.settle_ms;
}

bool MotionController::moving(uint32_t now) const {
  return this->has_height_ && this->change_ms_ != 0 && now - this->change_ms_ < this->settle_time_();
}

float MotionController::speed(uint32_t now) const {
  if (!this->moving(now) || this->speed_ == 0)
    return 0;
  // No step for a while means the desk is slower than the last estimate.
  uint32_t since = now - this->change_ms_;
  if (since > 80) {
    float cap = step_of(this->shown_) * 1000.0f / (since - 80);
    if (std::fabs(this->speed_) > cap)
      return sign_of(this->speed_) * cap;
  }
  return this->speed_;
}

float MotionController::estimate(uint32_t now) const {
  if (!this->has_height_)
    return 0;
  if (!this->moving(now))
    return this->shown_;
  float e = this->pos_at_change_ + this->speed(now) * (now - this->change_ms_) / 1000.0f;
  return clampf(e, band_low(this->shown_), band_high(this->shown_));
}

int8_t MotionController::direction(uint32_t now) const {
  if (this->phase_ == Phase::DRIVE)
    return this->drive_dir_;
  return sign_of(this->speed(now));
}

// Coast distance before learning: the box keeps going for the reaction time
// (still speeding up if it was), then ramps down over a roughly fixed time.
float MotionController::unit_coast_(float speed, float speed_at_ramp) const {
  float v = std::fabs(speed);
  float w = std::fmax(v, std::fabs(speed_at_ramp));
  return this->cfg_.reaction_s * (v + w) / 2.0f + w * this->cfg_.ramp_down_s / 2.0f;
}

float MotionController::predicted_coast(int8_t dir, float speed, float speed_at_ramp) const {
  return this->scale_[dir > 0 ? 0 : 1] * this->unit_coast_(speed, speed_at_ramp);
}

// While the box is still ramping up after a press, it keeps accelerating until
// it reacts to the release. The display lags, so also use the speed the ramp
// should have reached by now.
float MotionController::speed_at_ramp_(uint32_t now, float speed) const {
  float v = std::fabs(speed);
  if (v >= this->cfg_.max_speed * 0.95f)
    return v;
  float t = (now - this->drive_start_ms_) / 1000.0f - this->cfg_.start_delay_s;
  float by_time = t > 0 ? this->cfg_.accel * t : 0.0f;
  float at_ramp = std::fmax(v, by_time) + this->cfg_.accel * this->cfg_.reaction_s;
  return std::fmin(at_ramp, this->cfg_.max_speed);
}

// ---------------------------------------------------------------- commands

void MotionController::go_to(uint32_t now, float target) {
  // While the box's own limits may be gone, nothing stops the desk at the top
  // but our prediction, which can be a centimetre off on the whole-cm display.
  float hi = this->cfg_.max_height - (this->limits_suspect_ ? this->cfg_.suspect_margin : 0.0f);
  this->target_ = clampf(target, this->cfg_.min_height, hi);
  this->creep_ = false;
  this->start_command_(now);
}

void MotionController::creep_to(uint32_t now, float target) {
  this->target_ = clampf(target, this->cfg_.min_height, this->cfg_.max_height);
  this->creep_ = true;
  this->start_command_(now);
}

void MotionController::start_command_(uint32_t now) {
  this->has_target_ = true;
  this->presses_ = 0;
  this->woke_display_ = false;
  this->pending_ = Outcome::NONE;
  switch (this->phase_) {
    case Phase::IDLE:
      this->phase_ = Phase::WAIT;
      this->wait_until_ms_ = now;
      this->phase_since_ms_ = now;
      break;
    case Phase::EXTERNAL:
      // The box is running a preset. Any key cancels it (the box stops within
      // ~1 cm) and then ignores that key until it is released, so holding a key
      // can't take the run over: tap to cancel, and drive with a fresh press
      // once the desk stands still.
      this->start_tap_(now, this->external_dir_ != 0 ? this->external_dir_ : 1, Outcome::NONE);
      break;
    case Phase::DRIVE: {
      int8_t need = this->target_ > this->estimate(now) ? 1 : -1;
      if (need != this->drive_dir_)
        this->release_(now, Outcome::NONE);  // stop softly first, never reverse at speed
      break;
    }
    case Phase::TAP:
    case Phase::WAIT:
    case Phase::COAST:
      break;
  }
}

void MotionController::stop(uint32_t now) {
  this->has_target_ = false;
  switch (this->phase_) {
    case Phase::DRIVE:
      this->release_(now, Outcome::STOPPED);
      break;
    case Phase::EXTERNAL:
      this->start_tap_(now, this->external_dir_ != 0 ? this->external_dir_ : 1, Outcome::STOPPED);
      break;
    case Phase::TAP:
    case Phase::WAIT:
    case Phase::COAST:
      if (this->pending_ == Outcome::NONE)
        this->pending_ = Outcome::STOPPED;
      break;
    case Phase::IDLE:
      break;
  }
}

void MotionController::start_tap_(uint32_t now, int8_t dir, Outcome outcome) {
  this->tap_dir_ = dir;
  this->tap_until_ms_ = now + this->cfg_.tap_ms;
  this->pending_ = outcome;
  this->phase_ = Phase::TAP;
  this->phase_since_ms_ = now;
}

void MotionController::release_(uint32_t now, Outcome outcome) {
  float v = std::fabs(this->speed(now));
  this->release_timed_ = this->timed_ && outcome == Outcome::NONE;
  this->timed_ = false;
  this->release_learnable_ = outcome == Outcome::NONE && v >= 2.5f && !this->release_timed_;
  this->release_dir_ = this->drive_dir_;
  this->release_pos_ = this->estimate(now);
  this->release_unit_ = this->unit_coast_(v, this->speed_at_ramp_(now, v));
  this->pending_ = outcome;
  this->phase_ = Phase::COAST;
  this->phase_since_ms_ = now;
}

void MotionController::finish_(Outcome outcome) {
  this->phase_ = Phase::IDLE;
  this->outcome_ = outcome;
  this->has_target_ = false;
  this->pending_ = Outcome::NONE;
  this->presses_ = 0;
  this->woke_display_ = false;
  this->creep_ = false;
}

bool MotionController::within_tolerance_(float shown, float target) const {
  // Whole-cm leeway only when the display itself shows whole cm.
  float tol = coarse(shown) ? this->cfg_.coarse_tolerance : this->cfg_.fine_tolerance;
  return std::fabs(shown - target) <= tol + 0.001f;
}

int8_t MotionController::begin_drive_(uint32_t now) {
  if (!this->has_height_) {
    if (!this->woke_display_) {
      // A short press wakes the display so we learn where the desk is.
      this->woke_display_ = true;
      float mid = (this->cfg_.min_height + this->cfg_.max_height) / 2;
      this->start_tap_(now, this->target_ >= mid ? 1 : -1, Outcome::NONE);
      return this->tap_dir_;
    }
    this->finish_(Outcome::NO_HEIGHT);
    return 0;
  }
  float error = std::fabs(this->target_ - this->shown_);
  if (this->creep_) {
    // Creeping: one small step at a time, only towards the target, until the
    // display reaches it.
    if (this->presses_ == 0)
      this->drive_dir_ = this->target_ > this->shown_ ? 1 : -1;
    bool there = this->drive_dir_ > 0 ? this->shown_ >= this->target_ - 0.001f
                                      : this->shown_ <= this->target_ + 0.001f;
    if (there || this->presses_ >= this->cfg_.max_creep_steps) {
      this->finish_(there ? Outcome::REACHED : Outcome::NEAR);
      return 0;
    }
    if (this->presses_ == 0) {
      this->creep_ms_ = this->cfg_.creep_press_ms;
    } else {
      float moved = std::fabs(this->shown_ - this->timed_from_);
      uint32_t cap = coarse(this->shown_) ? this->cfg_.creep_press_max_coarse_ms : this->cfg_.creep_press_max_ms;
      if (moved > 0.4f)
        this->creep_ms_ = std::max<uint32_t>(this->cfg_.min_press_ms, this->creep_ms_ * 6 / 10);
      else if (moved < 0.1f)
        this->creep_ms_ = std::min<uint32_t>(cap, this->creep_ms_ + 50);
      this->creep_ms_ = std::min(this->creep_ms_, cap);
    }
    this->start_press_(now, this->creep_ms_);
    return this->drive_dir_;
  }
  if (this->within_tolerance_(this->shown_, this->target_)) {
    this->finish_(Outcome::REACHED);
    return 0;
  }
  if (this->presses_ > 0) {
    // A correction. One short press can't move the desk precisely by a few
    // millimetres, so small leftovers stay; and corrections never chase their
    // own overshoot back and forth.
    bool fine = !coarse(this->shown_) && !coarse(this->target_);
    float threshold = fine ? this->cfg_.correct_fine : this->cfg_.correct_coarse;
    if (error < threshold || this->presses_ > this->cfg_.max_corrections ||
        (this->presses_ > 1 && error >= this->last_error_)) {
      this->finish_(Outcome::NEAR);
      return 0;
    }
  }
  this->last_error_ = error;
  this->drive_dir_ = this->target_ > this->shown_ ? 1 : -1;
  // From standstill the display lags too much to steer a short move (and from
  // 100 cm its whole-cm steps are too coarse), so short moves and corrections
  // are presses timed from the learned short-press curve.
  bool coarse_region = coarse(this->shown_) || coarse(this->target_);
  float short_move = coarse_region ? this->cfg_.short_move_coarse : this->cfg_.short_move;
  if (this->presses_ > 0 || error < short_move) {
    this->start_timed_(now, error);
  } else {
    this->timed_ = false;
    this->presses_++;
    this->drive_start_ms_ = now;
    this->phase_ = Phase::DRIVE;
    this->phase_since_ms_ = now;
  }
  return this->drive_dir_;
}

void MotionController::start_timed_(uint32_t now, float distance) {
  float gain = this->gain_[this->drive_dir_ > 0 ? 0 : 1];
  float t = this->cfg_.correction_delay_s + std::sqrt(distance / gain);
  this->start_press_(now, clampf(t * 1000.0f, this->cfg_.min_press_ms, this->cfg_.max_correction_ms));
}

void MotionController::start_press_(uint32_t now, uint32_t ms) {
  this->timed_ = true;
  this->timed_until_ms_ = now + ms;
  this->timed_s_ = ms / 1000.0f;
  this->timed_from_ = this->shown_;
  this->presses_++;
  this->drive_start_ms_ = now;
  this->phase_ = Phase::DRIVE;
  this->phase_since_ms_ = now;
}

void MotionController::learn_() {
  if (this->release_timed_) {
    this->release_timed_ = false;
    if (this->creep_)
      return;  // creep presses are deliberately not sized by the curve
    // How far did the timed press move the desk?
    float moved = std::fabs(this->shown_ - this->timed_from_);
    float eff = this->timed_s_ - this->cfg_.correction_delay_s;
    bool near_end = this->shown_ <= this->cfg_.min_height + 0.5f || this->shown_ >= this->cfg_.max_height - 0.5f;
    if (eff > 0.03f && moved >= 0.1f && !near_end && !coarse(this->shown_)) {
      int i = this->release_dir_ > 0 ? 0 : 1;
      float g = clampf(0.5f * this->gain_[i] + 0.5f * moved / (eff * eff), 2.0f, 60.0f);
      if (std::fabs(g - this->gain_[i]) > 0.05f) {
        this->gain_[i] = g;
        this->learned_ = true;
      }
    }
    return;
  }
  if (!this->release_learnable_)
    return;
  this->release_learnable_ = false;
  // Near the ends of travel the box cuts the ramp short.
  if (this->shown_ <= this->cfg_.min_height + 1.0f || this->shown_ >= this->cfg_.max_height - 1.0f)
    return;
  float measured = this->release_dir_ * (this->shown_ - this->release_pos_);
  if (this->release_unit_ < 0.3f || measured <= 0)
    return;
  float ratio = measured / this->release_unit_;
  // Whole-cm readings are only good to half a centimetre: learn from them slowly.
  float weight = coarse(this->shown_) || coarse(this->release_pos_) ? 0.25f : 0.65f;
  int i = this->release_dir_ > 0 ? 0 : 1;
  float s = clampf((1 - weight) * this->scale_[i] + weight * ratio, 0.3f, 2.5f);
  if (std::fabs(s - this->scale_[i]) > 0.005f) {
    this->scale_[i] = s;
    this->learned_ = true;
  }
}

// ---------------------------------------------------------------- the loop

int8_t MotionController::update(uint32_t now) {
  switch (this->phase_) {
    case Phase::IDLE: {
      float v = this->speed(now);
      if (this->moving(now) && std::fabs(v) > 0.3f) {
        this->phase_ = Phase::EXTERNAL;
        this->external_dir_ = sign_of(v);
        this->phase_since_ms_ = now;
      }
      return 0;
    }

    case Phase::EXTERNAL: {
      bool mv = this->moving(now);
      float v = this->speed(now);
      if (mv && v != 0)
        this->external_dir_ = sign_of(v);
      float est = this->estimate(now);
      const Config &c = this->cfg_;
      // Someone else's motion going past our limits means the box's own limits
      // are gone: stop it. Approaching its upper limit the box slows down over
      // the last centimetre, so arriving there at speed is already a runaway.
      bool too_high = this->shown_ >= c.max_height + c.guard_margin ||
                      (this->shown_ >= c.max_height - 0.01f && this->last_step_speed_ >= c.guard_speed) ||
                      (this->limits_suspect_ && est >= c.max_height - c.suspect_guard_band);
      if (mv && v > 0.3f && too_high) {
        this->limits_suspect_ = true;
        this->start_tap_(now, -1, Outcome::GUARD);
        return this->tap_dir_;
      }
      bool too_low = est < c.min_height - c.guard_margin;
      if (mv && v < -0.3f && too_low) {
        this->limits_suspect_ = true;
        this->start_tap_(now, 1, Outcome::GUARD);
        return this->tap_dir_;
      }
      if (!mv)
        this->phase_ = Phase::IDLE;
      return 0;
    }

    case Phase::TAP:
      if (static_cast<int32_t>(now - this->tap_until_ms_) < 0)
        return this->tap_dir_;
      this->phase_ = Phase::WAIT;
      this->phase_since_ms_ = now;
      this->wait_until_ms_ = now + this->settle_time_();
      return 0;

    case Phase::WAIT: {
      if (!this->has_height_) {
        if (this->has_target_ && this->pending_ == Outcome::NONE && !this->woke_display_)
          return this->begin_drive_(now);
        if (now - this->phase_since_ms_ > this->cfg_.start_timeout_ms)
          this->finish_(Outcome::NO_HEIGHT);
        return 0;
      }
      if (this->moving(now) || static_cast<int32_t>(now - this->wait_until_ms_) < 0) {
        if (now - this->phase_since_ms_ > this->cfg_.wait_timeout_ms)
          this->finish_(this->pending_ != Outcome::NONE ? this->pending_ : Outcome::TIMEOUT);
        return 0;
      }
      if (this->has_target_ && this->pending_ == Outcome::NONE)
        return this->begin_drive_(now);
      this->finish_(this->pending_ != Outcome::NONE ? this->pending_ : Outcome::STOPPED);
      return 0;
    }

    case Phase::DRIVE: {
      uint32_t since_start = now - this->drive_start_ms_;
      bool started = this->change_ms_ != 0 && static_cast<int32_t>(this->change_ms_ - this->drive_start_ms_) > 0;
      if (since_start > this->cfg_.max_drive_ms) {
        this->release_(now, Outcome::TIMEOUT);
        return 0;
      }
      if (!started) {
        if (since_start > this->cfg_.start_timeout_ms) {
          bool frames = static_cast<int32_t>(this->last_frame_ms_ - this->drive_start_ms_) > 0 &&
                        now - this->last_frame_ms_ < this->cfg_.stale_ms;
          this->release_(now, frames ? Outcome::STALLED : Outcome::NO_HEIGHT);
          return 0;
        }
      } else {
        if (now - this->last_frame_ms_ > this->cfg_.stale_ms) {
          this->release_(now, Outcome::NO_HEIGHT);
          return 0;
        }
        if (now - this->change_ms_ > this->cfg_.stall_ms) {
          // It moved, then stopped while the key was still held: a limit (or an obstacle).
          this->release_(now, Outcome::LIMIT);
          return 0;
        }
      }
      float est = this->estimate(now);
      float v = this->speed(now);
      // Moving against the held key: the box hit something and is backing off.
      // Let go at once so it isn't pushed into the obstacle again. While a key
      // is held the display never steps backwards otherwise.
      if (started && this->last_step_dir_ == -this->drive_dir_) {
        this->release_(now, Outcome::COLLISION);
        return 0;
      }
      if (this->timed_) {
        bool past = this->drive_dir_ > 0 ? est >= this->target_ : est <= this->target_;
        if (past || static_cast<int32_t>(now - this->timed_until_ms_) >= 0) {
          this->release_(now, Outcome::NONE);
          return 0;
        }
        return this->drive_dir_;
      }
      // During the soft start the display steps are too sparse (and the first
      // speed after a pause is meaningless), so also go by where the ramp should
      // have taken the desk. Erring this way only stops the desk early.
      float t = since_start / 1000.0f - this->cfg_.start_delay_s;
      if (t > 0 && std::fabs(v) < this->cfg_.max_speed * 0.95f) {
        float v_model = std::fmin(this->cfg_.accel * t, this->cfg_.max_speed);
        if (v_model > std::fabs(v)) {
          v = this->drive_dir_ * v_model;
          float lo = band_low(this->shown_), hi = band_high(this->shown_);
          float from = started ? this->pos_at_change_ : this->shown_;
          float dt = started ? (now - this->change_ms_) / 1000.0f : 0.0f;
          float moved = started ? v_model * dt : 0.5f * this->cfg_.accel * t * t;
          float model_est = clampf(from + this->drive_dir_ * moved, lo, hi);
          est = this->drive_dir_ > 0 ? std::fmax(est, model_est) : std::fmin(est, model_est);
        }
      }
      float coast = this->predicted_coast(this->drive_dir_, v, this->speed_at_ramp_(now, v));
      float final_pos = est + this->drive_dir_ * coast;
      bool arrive = this->drive_dir_ > 0 ? final_pos >= this->target_ : final_pos <= this->target_;
      if (arrive && since_start >= this->cfg_.min_press_ms) {
        this->release_(now, Outcome::NONE);
        return 0;
      }
      return this->drive_dir_;
    }

    case Phase::COAST: {
      bool settled = !this->moving(now) && now - this->phase_since_ms_ >= this->settle_time_();
      if (!settled && now - this->phase_since_ms_ < 5000)
        return 0;
      this->learn_();
      if (this->pending_ != Outcome::NONE) {
        this->finish_(this->pending_);
        return 0;
      }
      if (!this->has_target_) {
        this->finish_(Outcome::STOPPED);
        return 0;
      }
      return this->begin_drive_(now);
    }
  }
  return 0;
}

}  // namespace motion
}  // namespace loctek_desk
}  // namespace esphome
