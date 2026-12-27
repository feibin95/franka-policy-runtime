#pragma once

#include <array>
#include <string>
#include <vector>

namespace single_axis_control
{
enum class Mode {position, velocity, effort, idle};
using Keys = std::vector<std::string>;

struct Joint
{
  explicit Joint(const std::string & name)
  : keys{name + "/position", name + "/velocity", name + "/effort"} {}

  const std::array<std::string, 3> keys;
  Mode active{Mode::idle};
  double hold{0.0};

  // Evaluate the complete request without writing a command or changing ownership.
  // Keys for other joints (including other hardware components) are irrelevant.
  bool plan(const Keys & start, const Keys & stop, Mode & next, bool & changed) const
  {
    next = active;
    changed = false;
    for (const auto & key : stop) {
      for (size_t i = 0; i < keys.size(); ++i) {
        if (key != keys[i]) {continue;}
        if (next != static_cast<Mode>(i)) {return false;}
        next = Mode::idle;
        changed = true;
      }
    }
    for (const auto & key : start) {
      for (size_t i = 0; i < keys.size(); ++i) {
        if (key != keys[i]) {continue;}
        if (next != Mode::idle) {return false;}
        next = static_cast<Mode>(i);
        changed = true;
      }
    }
    return true;
  }
};
}  // namespace single_axis_control
