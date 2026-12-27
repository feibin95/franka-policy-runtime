#pragma once

#include <array>
#include <string>
#include <vector>

namespace phase11d
{
using JointValues = std::array<double, 7>;
using Names = std::vector<std::string>;

inline const Names & joints()
{
  static const Names names{
    "robot0_joint1", "robot0_joint2", "robot0_joint3", "robot0_joint4",
    "robot0_joint5", "robot0_joint6", "robot0_joint7"};
  return names;
}

inline Names efforts()
{
  Names names;
  for (const auto & joint : joints()) {names.push_back(joint + "/effort");}
  return names;
}

struct Ports
{
  JointValues position{};
  JointValues velocity{};
  JointValues effort{};
  bool active = false;
};

Ports & ports();
}  // namespace phase11d
