#pragma once

// Motor duty-cycle budget. The control box is rated 2 minutes on, 18 off; run
// longer and it stops with E01/E02 until the motors cool. A leaky bucket models
// that: it fills one second per second of running and drains one second per
// nine idle seconds. The level is saved with a wall-clock timestamp so cooling
// while the ESP was off or rebooting counts too.
//
// No ESPHome dependencies, so it can be unit-tested on a PC.

#include <cstdint>

namespace esphome {
namespace loctek_desk {

class MotorHeat {
 public:
  // limit_s: the most stored running time to allow; cool_ratio: seconds drained
  // per idle second (on/off ratio of the rating, 2/18).
  void configure(float limit_s, float cool_ratio) {
    this->limit_ = limit_s;
    this->cool_ = cool_ratio;
  }

  void update(uint32_t now_ms, bool running) {
    if (this->last_ms_ == 0) {
      this->last_ms_ = now_ms;
      return;
    }
    float dt = (now_ms - this->last_ms_) / 1000.0f;
    this->last_ms_ = now_ms;
    if (dt <= 0 || dt > 5)
      return;  // a stall in the loop says nothing about the motors
    if (running) {
      this->level_ += dt;
    } else {
      this->level_ -= dt * this->cool_;
      if (this->level_ < 0)
        this->level_ = 0;
    }
  }

  // Restore a saved level; idle_s is how long the motors have been off since.
  void restore(float level, float idle_s) {
    this->level_ = level > 0 ? level : 0;
    this->cool_for(idle_s);
  }
  void cool_for(float idle_s) {
    if (idle_s <= 0)
      return;
    this->level_ -= idle_s * this->cool_;
    if (this->level_ < 0)
      this->level_ = 0;
  }

  float level() const { return this->level_; }
  float limit() const { return this->limit_; }
  bool exceeded() const { return this->level_ >= this->limit_; }
  // Whether a move expected to run `seconds` fits in the budget.
  bool allows(float seconds) const { return this->level_ + seconds <= this->limit_; }
  // Seconds of rest until a move of `seconds` fits.
  float wait_for(float seconds) const {
    float over = this->level_ + seconds - this->limit_;
    return over > 0 ? over / this->cool_ : 0;
  }

 protected:
  float limit_{110};
  float cool_{2.0f / 18.0f};
  float level_{0};
  uint32_t last_ms_{0};
};

}  // namespace loctek_desk
}  // namespace esphome
