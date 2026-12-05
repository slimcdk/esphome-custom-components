#include "stepper.h"
#include "esphome/core/log.h"
#include "esphome/core/hal.h"

namespace esphome {
namespace stepper {

static const char *const TAG = "stepper";

void Stepper::calculate_speed_(time_t now = micros()) {
  // delta t since last calculation in seconds
  float dt = (now - this->last_calculation_) * 1e-6f;
  this->last_calculation_ = now;
  if (this->has_reached_target()) {
    this->current_speed_ = 0.0f;
    this->motion_direction_ = Direction::STANDSTILL;
    return;
  }

  const int32_t to_target = int32_t(this->target_position) - int32_t(this->current_position);
  const Direction wanted_direction = (to_target > 0 ? Direction::FORWARD : Direction::BACKWARD);

  /* A new target on the other side of the current position must not flip the
   * direction straight away. current_speed_ is a magnitude, so without this
   * the motor would simply invert its direction at whatever speed it is
   * running at, skipping the whole deceleration/acceleration ramp. Anything
   * with inertia loses steps there. Brake down to a standstill first and
   * accept the new direction only once stopped. */
  const bool reversing =
      (this->motion_direction_ != Direction::STANDSTILL && this->motion_direction_ != wanted_direction);

  int32_t num_steps = abs(to_target);
  // (v_0)^2 / 2*a
  float v_squared = this->current_speed_ * this->current_speed_;
  auto steps_to_decelerate = static_cast<int32_t>(v_squared / (2 * this->deceleration_));
  if (reversing || num_steps <= steps_to_decelerate) {
    // need to start decelerating
    this->current_speed_ -= this->deceleration_ * dt;
  } else {
    // we can still accelerate
    this->current_speed_ += this->acceleration_ * dt;
  }
  this->current_speed_ = clamp(this->current_speed_, 0.0f, this->max_speed_);

  if (reversing) {
    // Keep turning the old way until the ramp has brought us to a halt.
    if (this->current_speed_ <= 0.0f) {
      this->motion_direction_ = Direction::STANDSTILL;
    }
  } else {
    this->motion_direction_ = wanted_direction;
  }
}
Direction Stepper::should_step_(time_t now = micros()) {
  this->calculate_speed_(now);
  if (this->current_speed_ == 0.0f || this->motion_direction_ == Direction::STANDSTILL) {
    this->current_direction = Direction::STANDSTILL;
    return this->current_direction;
  }

  // assumes this method is called in a constant interval
  uint32_t dt = now - this->last_step_;
  if (dt >= (1 / this->current_speed_) * 1e6f) {
    /* Step in the direction the motor is actually turning. While braking for
     * a reversal that differs from the direction of the target. */
    const Direction dir_ = this->motion_direction_;
    this->current_direction = dir_;
    this->current_position += (int32_t) dir_;
    this->last_step_ = now;
    return dir_;
  }

  this->current_direction = Direction::STANDSTILL;
  return this->current_direction;
}

int32_t Stepper::should_step_() {
  uint32_t now = micros();
  return (int32_t) this->should_step_(now);
}

}  // namespace stepper
}  // namespace esphome
