#include "single_axis_control/mode.hpp"
#include "single_axis_control/physics.hpp"
#include "single_axis_control/plant.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include "hardware_interface/system_interface.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/logging.hpp"

namespace single_axis_control
{
using Callback = hardware_interface::CallbackReturn;
using Result = hardware_interface::return_type;

// The teaching model has one free slider and, in the resource lab, one
// independent rotor with inertia 1 kg m^2. Both use the same Euler integrator.
class SimplePhysics final : public Physics
{
public:
  SimplePhysics(const Keys & names, double mass)
  {
    for (const auto & name : names) {plants_.emplace_back(name == "axis" ? mass : 1.0);}
  }

  JointState read(size_t i) const override
  {
    const auto & p = plants_[i];
    return {p.position(), p.velocity(), p.applied_force()};
  }

  void step(const std::vector<double> & efforts) override
  {
    for (size_t i = 0; i < plants_.size(); ++i) {
      plants_[i].set_force(efforts[i]);
      plants_[i].step();
    }
  }

private:
  std::vector<Plant> plants_;
};

// Shared ROS hardware contract. Both plugins expose the same state and command
// handles. Controller Manager arbitrates identical handles, and this driver also
// forbids two different command modes driving one joint at the same time.
class SimulatedHardware : public hardware_interface::SystemInterface
{
public:
  Callback on_init(const hardware_interface::HardwareComponentInterfaceParams & params) override
  {
    if (SystemInterface::on_init(params) != Callback::SUCCESS) {return Callback::ERROR;}
    try {
      Keys names;
      for (const auto & j : info_.joints) {
        if (!valid_interfaces(j.command_interfaces) || !valid_interfaces(j.state_interfaces)) {
          throw std::invalid_argument(j.name + " needs position, velocity and effort handles");
        }
        names.push_back(j.name);
        joints_.emplace_back(j.name);
      }
      if (names != Keys{"axis"} && names != Keys{"axis", "wrist"}) {
        throw std::invalid_argument("Expected axis or axis + wrist");
      }
      position_drive_ = PositionDrive(parameter("kp", 4), parameter("kd", 4));
      kv_ = parameter("kv", 4);
      if (kv_ <= 0) {throw std::invalid_argument("kv must be positive");}
      physics_ = create_physics(names, parameter("mass", 1));
      efforts_.resize(joints_.size());
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_logger(), "Cannot initialize simulation: %s", error.what());
      return Callback::ERROR;
    }
    return Callback::SUCCESS;
  }

  Callback on_configure(const rclcpp_lifecycle::State &) override
  {
    publish_state();
    return Callback::SUCCESS;
  }

  Callback on_activate(const rclcpp_lifecycle::State &) override
  {
    for (size_t i = 0; i < joints_.size(); ++i) {handoff(i, Mode::idle);}
    return Callback::SUCCESS;
  }

  Result prepare_command_mode_switch(const Keys & start, const Keys & stop) override
  {
    for (const auto & joint : joints_) {
      Mode next;
      bool changed;
      if (!joint.plan(start, stop, next, changed)) {
        RCLCPP_ERROR(get_logger(), "Conflicting mode or invalid release on %s",
          joint.keys[0].c_str());
        return Result::ERROR;
      }
    }
    return Result::OK;
  }

  Result perform_command_mode_switch(const Keys & start, const Keys & stop) override
  {
    std::array<Mode, 2> next{};
    std::array<bool, 2> changed{};
    for (size_t i = 0; i < joints_.size(); ++i) {
      if (!joints_[i].plan(start, stop, next[i], changed[i])) {return Result::ERROR;}
    }
    for (size_t i = 0; i < joints_.size(); ++i) {
      if (changed[i]) {handoff(i, next[i]);}
    }
    return Result::OK;
  }

  Result read(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    publish_state();
    return Result::OK;
  }

  Result write(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    for (size_t i = 0; i < joints_.size(); ++i) {
      const auto & joint = joints_[i];
      const auto state = physics_->read(i);
      switch (joint.active) {
        case Mode::idle:
          efforts_[i] = position_drive_.force(joint.hold, state.position, state.velocity);
          break;
        case Mode::position:
          efforts_[i] = position_drive_.force(
            get_command(joint.keys[0]), state.position, state.velocity);
          break;
        case Mode::velocity:
          efforts_[i] = kv_ * (get_command(joint.keys[1]) - state.velocity);
          break;
        case Mode::effort:
          efforts_[i] = get_command(joint.keys[2]);
          break;
      }
      if (!std::isfinite(efforts_[i])) {return Result::ERROR;}
    }
    physics_->step(efforts_);
    return Result::OK;
  }

protected:
  virtual std::unique_ptr<Physics> create_physics(const Keys & names, double mass) = 0;

private:
  static bool valid_interfaces(const std::vector<hardware_interface::InterfaceInfo> & handles)
  {
    if (handles.size() != 3) {return false;}
    for (const auto * name : {"position", "velocity", "effort"}) {
      if (std::none_of(handles.begin(), handles.end(),
          [name](const auto & handle) {return handle.name == name;})) {return false;}
    }
    return true;
  }

  double parameter(const std::string & name, double fallback) const
  {
    const auto entry = info_.hardware_parameters.find(name);
    if (entry == info_.hardware_parameters.end()) {return fallback;}
    size_t parsed;
    const double value = std::stod(entry->second, &parsed);
    if (!std::isfinite(value) || parsed != entry->second.size()) {
      throw std::invalid_argument("Invalid hardware parameter: " + name);
    }
    return value;
  }

  void handoff(size_t i, Mode next)
  {
    auto & joint = joints_[i];
    // Never overwrite physical state or another joint's command. Clear even
    // when one controller replaces another on exactly the same handle.
    joint.active = next;
    joint.hold = physics_->read(i).position;
    set_command(joint.keys[0], joint.hold);
    set_command(joint.keys[1], 0.0);
    set_command(joint.keys[2], 0.0);
  }

  void publish_state()
  {
    for (size_t i = 0; i < joints_.size(); ++i) {
      const auto state = physics_->read(i);
      const auto & keys = joints_[i].keys;
      set_state(keys[0], state.position);
      set_state(keys[1], state.velocity);
      set_state(keys[2], state.effort);
    }
  }

  std::unique_ptr<Physics> physics_;
  std::vector<Joint> joints_;
  std::vector<double> efforts_;
  PositionDrive position_drive_;
  double kv_ = 4;
};

class SingleAxisHardware final : public SimulatedHardware
{
  std::unique_ptr<Physics> create_physics(const Keys & names, double mass) override
  {
    return std::make_unique<SimplePhysics>(names, mass);
  }
};

class MujocoHardware final : public SimulatedHardware
{
  std::unique_ptr<Physics> create_physics(const Keys & names, double mass) override
  {
    return make_mujoco(info_.hardware_parameters.at("model_path"), names, mass);
  }
};
}  // namespace single_axis_control

PLUGINLIB_EXPORT_CLASS(single_axis_control::SingleAxisHardware, hardware_interface::SystemInterface)
PLUGINLIB_EXPORT_CLASS(single_axis_control::MujocoHardware, hardware_interface::SystemInterface)
