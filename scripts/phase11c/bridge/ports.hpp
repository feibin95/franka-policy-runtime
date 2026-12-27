#pragma once

#include <array>
#include <string>

namespace phase11c
{
using JointValues = std::array<double, 7>;
using PoseValues = std::array<double, 12>;

enum class Mode {off, osc, jtc};

inline std::string pose_interface(size_t i)
{
  return "eef/pose_" + std::to_string(i);
}

struct Ports
{
  JointValues position;
  JointValues velocity;
  JointValues joint_reference;
  JointValues joint_velocity_reference;
  PoseValues pose_reference;
  Mode mode = Mode::off;
};
Ports & ports();
}  // namespace phase11c
