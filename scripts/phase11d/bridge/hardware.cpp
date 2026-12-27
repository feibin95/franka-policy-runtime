#include "ports.hpp"

#include <algorithm>
#include <limits>

#include "hardware_interface/system_interface.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace phase11d
{
Ports & ports()
{
  static Ports shared;
  return shared;
}

class LiberoEffort final : public hardware_interface::SystemInterface
{
public:
  using Return = hardware_interface::return_type;
  using Callback = hardware_interface::CallbackReturn;

  Callback on_configure(const rclcpp_lifecycle::State &) override
  {
    if (info_.joints.size() != joints().size()) {return Callback::ERROR;}
    for (size_t i = 0; i < joints().size(); ++i) {
      const auto & joint = info_.joints[i];
      if (joint.name != joints()[i] || joint.command_interfaces.size() != 1 ||
          joint.command_interfaces.front().name != "effort" || joint.state_interfaces.size() != 2)
      {
        return Callback::ERROR;
      }
      position_names_.push_back(joint.name + "/position");
      velocity_names_.push_back(joint.name + "/velocity");
    }
    effort_names_ = efforts();
    publish_state();
    return Callback::SUCCESS;
  }

  Return prepare_command_mode_switch(const Names & start, const Names & stop) override
  {
    if (start.empty() && stop.empty()) {return Return::OK;}
    const auto & changed = ports().active ? stop : start;
    const auto & other = ports().active ? start : stop;
    return other.empty() && std::is_permutation(changed.begin(), changed.end(),
      effort_names_.begin(), effort_names_.end()) ? Return::OK : Return::ERROR;
  }

  Return perform_command_mode_switch(const Names & start, const Names & stop) override
  {
    if (prepare_command_mode_switch(start, stop) != Return::OK) {return Return::ERROR;}
    if (!start.empty() || !stop.empty()) {
      ports().active = !start.empty();
      ports().effort.fill(std::numeric_limits<double>::quiet_NaN());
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
    if (ports().active) {
      for (size_t i = 0; i < effort_names_.size(); ++i) {
        ports().effort[i] = get_command<double>(effort_names_[i]);
      }
    }
    return Return::OK;
  }

private:
  void publish_state()
  {
    for (size_t i = 0; i < joints().size(); ++i) {
      set_state(position_names_[i], ports().position[i]);
      set_state(velocity_names_[i], ports().velocity[i]);
    }
  }

  Names position_names_;
  Names velocity_names_;
  Names effort_names_;
};
}  // namespace phase11d

PLUGINLIB_EXPORT_CLASS(phase11d::LiberoEffort, hardware_interface::SystemInterface)
