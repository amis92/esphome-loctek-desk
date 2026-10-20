#pragma once

// Home Assistant entities backed by the desk hub.

#include "esphome/core/component.h"
#include "esphome/core/helpers.h"
#include "loctek_desk.h"

#ifdef USE_COVER
#include "esphome/components/cover/cover.h"
#endif
#ifdef USE_NUMBER
#include "esphome/components/number/number.h"
#endif
#ifdef USE_BUTTON
#include "esphome/components/button/button.h"
#endif
#ifdef USE_SWITCH
#include "esphome/components/switch/switch.h"
#endif

#include <cmath>

namespace esphome {
namespace loctek_desk {

#ifdef USE_COVER
// The desk as a cover: 0 % at the lowest allowed height, 100 % at the highest.
class DeskCover : public cover::Cover, public Component, public Parented<LoctekDesk> {
 public:
  void setup() override {
    this->parent_->add_on_state_callback([this]() { this->update_(); });
    this->update_();
  }
  float get_setup_priority() const override { return setup_priority::DATA - 1; }

  cover::CoverTraits get_traits() override {
    cover::CoverTraits traits;
    traits.set_supports_position(true);
    traits.set_supports_stop(true);
    traits.set_supports_toggle(false);
    traits.set_is_assumed_state(false);
    return traits;
  }

 protected:
  void control(const cover::CoverCall &call) override {
    if (call.get_stop()) {
      this->parent_->stop();
      return;
    }
    auto pos = call.get_position();
    if (!pos.has_value())
      return;
    float p = *pos;
    if (p >= 1.0f) {
      this->parent_->move_up();
    } else if (p <= 0.0f) {
      this->parent_->move_down();
    } else {
      float lo = this->parent_->min_height(), hi = this->parent_->max_height();
      this->parent_->go_to(lo + p * (hi - lo));
    }
  }

  void update_() {
    if (!this->parent_->has_height())
      return;
    float lo = this->parent_->min_height(), hi = this->parent_->max_height();
    float p = (this->parent_->height() - lo) / (hi - lo);
    p = std::fmin(std::fmax(p, 0.0f), 1.0f);
    int8_t dir = this->parent_->direction();
    auto op = dir > 0 ? cover::COVER_OPERATION_OPENING
                      : (dir < 0 ? cover::COVER_OPERATION_CLOSING : cover::COVER_OPERATION_IDLE);
    if (std::fabs(p - this->position) < 0.0005f && op == this->current_operation && this->published_)
      return;
    this->position = p;
    this->current_operation = op;
    this->published_ = true;
    this->publish_state(false);
  }

  bool published_{false};
};
#endif

#ifdef USE_NUMBER
// Desk height in cm: shows where the desk is heading while it moves to a
// target, and where it is otherwise. Setting it moves the desk.
class TargetHeightNumber : public number::Number, public Component, public Parented<LoctekDesk> {
 public:
  void setup() override {
    this->parent_->add_on_state_callback([this]() { this->update_(); });
    this->update_();
  }
  float get_setup_priority() const override { return setup_priority::DATA - 1; }

 protected:
  void control(float value) override { this->parent_->go_to(value); }

  void update_() {
    float v;
    if (this->parent_->has_target()) {
      v = this->parent_->target();
    } else if (this->parent_->has_height()) {
      v = this->parent_->height();
    } else {
      return;
    }
    if (this->has_state() && this->state == v)
      return;
    this->publish_state(v);
  }
};
#endif

#ifdef USE_BUTTON
class DeskButton : public button::Button, public Parented<LoctekDesk> {
 public:
  void set_action(DeskAction action) { this->action_ = action; }

 protected:
  void press_action() override { this->parent_->run_action(this->action_); }
  DeskAction action_{ACTION_STOP};
};
#endif

#ifdef USE_SWITCH
// Child lock (hold M for 5 s on the handset). The box doesn't report it
// directly: it shows "LoC" when a key is pressed while locked, and moving
// proves it is off.
class ChildLockSwitch : public switch_::Switch, public Component, public Parented<LoctekDesk> {
 public:
  void setup() override {
    this->parent_->add_on_state_callback([this]() { this->update_(); });
    this->update_();
  }
  float get_setup_priority() const override { return setup_priority::DATA - 1; }

 protected:
  void write_state(bool state) override { this->parent_->set_child_lock(state); }
  void update_() {
    bool locked = this->parent_->child_locked();
    if (locked != this->state)
      this->publish_state(locked);
  }
};
#endif

}  // namespace loctek_desk
}  // namespace esphome
