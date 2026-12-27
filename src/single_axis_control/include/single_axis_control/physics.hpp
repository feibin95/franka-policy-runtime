#pragma once

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace single_axis_control
{
struct JointState
{
  double position;
  double velocity;
  double effort;
};

// One synchronized, 10 ms step for all joints, in the order given by the URDF.
class Physics
{
public:
  virtual ~Physics() = default;
  virtual JointState read(std::size_t i) const = 0;
  virtual void step(const std::vector<double> & efforts) = 0;
};

std::unique_ptr<Physics> make_mujoco(
  const std::string & model_path, const std::vector<std::string> & joints, double mass);
}  // namespace single_axis_control
