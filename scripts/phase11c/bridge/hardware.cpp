#include "ports.hpp"

#include <algorithm>
#include <limits>

#include "hardware_interface/system_interface.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace phase11c
{
Ports & ports()
{
  static Ports data{};
  return data;
}

class LiberoPorts final : public hardware_interface::SystemInterface
{
public:
  using Return = hardware_interface::return_type;
  using Names = std::vector<std::string>;

  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    if (info_.joints.size() != ports().position.size() || info_.gpios.size() != 1 ||
        info_.gpios.front().name != "eef" ||
        info_.gpios.front().command_interfaces.size() != ports().pose_reference.size())
    {
      return hardware_interface::CallbackReturn::ERROR;
    }
    for (const auto & joint : info_.joints) {joint_commands_.push_back(joint.name + "/position");}
    for (const auto & joint : info_.joints) {joint_commands_.push_back(joint.name + "/velocity");}
    for (size_t i = 0; i < ports().pose_reference.size(); ++i) {
      if (info_.gpios.front().command_interfaces[i].name != "pose_" + std::to_string(i)) {
        return hardware_interface::CallbackReturn::ERROR;
      }
      pose_commands_.push_back(pose_interface(i));
    }
    publish_state();
    reset_commands();
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  Return prepare_command_mode_switch(const Names & start, const Names & stop) override
  {
    Mode next;
    return switch_mode(start, stop, next);
  }

  Return perform_command_mode_switch(const Names & start, const Names & stop) override
  {
    Mode next;
    const auto result = switch_mode(start, stop, next);
    if (result != Return::OK) {return result;}
    if (!start.empty() || !stop.empty()) {
      reset_commands();
      ports().mode = next;
    }
    return Return::OK;
  }

  Return read(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    publish_state();
    return Return::OK;
  }

  Return write(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    if (ports().mode == Mode::jtc) {
      for (size_t i = 0; i < ports().position.size(); ++i) {
        ports().joint_reference[i] = get_command(joint_commands_[i]);
        ports().joint_velocity_reference[i] = get_command(
          joint_commands_[i + ports().position.size()]);
      }
    } else if (ports().mode == Mode::osc) {
      for (size_t i = 0; i < pose_commands_.size(); ++i) {
        ports().pose_reference[i] = get_command(pose_commands_[i]);
      }
    }
    return Return::OK;
  }

private:
  static bool whole_group(const Names & names, const Names & group)
  {
    return names.size() == group.size() &&
           std::is_permutation(names.begin(), names.end(), group.begin());
  }

  Return switch_mode(const Names & start, const Names & stop, Mode & next) const
  {
    next = ports().mode;
    if (!stop.empty()) {
      if ((next == Mode::jtc && whole_group(stop, joint_commands_)) ||
          (next == Mode::osc && whole_group(stop, pose_commands_)))
      {
        next = Mode::off;
      } else {
        return Return::ERROR;
      }
    }
    if (start.empty()) {return Return::OK;}
    if (next != Mode::off) {return Return::ERROR;}
    if (whole_group(start, joint_commands_)) {
      next = Mode::jtc;
    } else if (whole_group(start, pose_commands_)) {
      next = Mode::osc;
    } else {
      return Return::ERROR;
    }
    return Return::OK;
  }

  void reset_commands()
  {
    const auto unset = std::numeric_limits<double>::quiet_NaN();
    ports().joint_reference.fill(unset);
    ports().joint_velocity_reference.fill(unset);
    ports().pose_reference.fill(unset);
    for (size_t i = 0; i < ports().position.size(); ++i) {
      set_command(joint_commands_[i], ports().position[i]);
      set_command(joint_commands_[i + ports().position.size()], 0.0);
    }
    for (const auto & command : pose_commands_) {set_command(command, unset);}
  }

  void publish_state()
  {
    for (size_t i = 0; i < info_.joints.size(); ++i) {
      const auto & name = info_.joints[i].name;
      set_state(name + "/position", ports().position[i]);
      set_state(name + "/velocity", ports().velocity[i]);
    }
  }

  Names joint_commands_;
  Names pose_commands_;
};
}  // namespace phase11c

PLUGINLIB_EXPORT_CLASS(phase11c::LiberoPorts, hardware_interface::SystemInterface)
