#ifndef SINGLE_AXIS_CONTROL__PLANT_HPP_
#define SINGLE_AXIS_CONTROL__PLANT_HPP_

#include <cmath>
#include <stdexcept>

namespace single_axis_control
{
class Plant
{
public:
  static constexpr double dt_seconds = 0.01;

  explicit Plant(double mass = 1.0) : mass_(mass)
  {
    if (!std::isfinite(mass) || mass <= 0.0) {
      throw std::invalid_argument("mass must be finite and positive");
    }
  }

  void set_force(double newtons)
  {
    if (!std::isfinite(newtons)) {
      throw std::invalid_argument("force must be finite");
    }
    force_ = newtons;
  }

  void step()
  {
    applied_force_ = force_;
    const double acceleration = applied_force_ / mass_;
    velocity_ += acceleration * dt_seconds;
    position_ += velocity_ * dt_seconds;
  }

  double position() const { return position_; }
  double velocity() const { return velocity_; }
  double applied_force() const { return applied_force_; }

private:
  double mass_;
  double position_ = 0.0;
  double velocity_ = 0.0;
  double force_ = 0.0;
  double applied_force_ = 0.0;
};

class PositionDrive
{
public:
  static constexpr double default_gain = 4.0;

  explicit PositionDrive(double kp = default_gain, double kd = default_gain)
  : kp_(kp), kd_(kd)
  {
    if (!std::isfinite(kp) || kp < 0.0 || !std::isfinite(kd) || kd < 0.0) {
      throw std::invalid_argument("kp and kd must be finite and nonnegative");
    }
  }

  double force(double target, double position, double velocity) const
  {
    return kp_ * (target - position) - kd_ * velocity;
  }

private:
  double kp_;
  double kd_;
};
}  // namespace single_axis_control

#endif  // SINGLE_AXIS_CONTROL__PLANT_HPP_
