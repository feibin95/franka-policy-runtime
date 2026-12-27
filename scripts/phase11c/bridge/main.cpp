#include "ports.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <future>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <thread>

#include "controller_manager/controller_manager.hpp"
#include "joint_trajectory_controller/joint_trajectory_controller.hpp"
#include "rcl/time.h"

namespace phase11c
{
using namespace std::chrono_literals;
using Result = controller_interface::return_type;
using Names = std::vector<std::string>;
constexpr int64_t period_ns = 2'000'000;
constexpr auto jtc_name = "libero_jtc";
constexpr auto osc_name = "libero_cartesian";
bool switching = false;

class Jtc final : public joint_trajectory_controller::JointTrajectoryController
{
public:
  explicit Jtc(Names names) : names_(std::move(names)) {}

  rclcpp::NodeOptions define_custom_node_options() const override
  {
    auto options = JointTrajectoryController::define_custom_node_options();
    options.append_parameter_override("joints", names_);
    options.append_parameter_override("command_interfaces", Names{"position", "velocity"});
    options.append_parameter_override("state_interfaces", Names{"position", "velocity"});
    options.append_parameter_override("allow_nonzero_velocity_at_trajectory_end", true);
    options.append_parameter_override("use_sim_time", true);
    return options;
  }

  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override
  {
    auto result = JointTrajectoryController::on_configure(state);
    joint_command_subscriber_.reset();
    action_server_.reset();
    return result;
  }

  Result update(const rclcpp::Time & time, const rclcpp::Duration & period) override
  {
    if (switching) {return Result::OK;}
    ++updates_;
    return JointTrajectoryController::update(time, period);
  }

  uint64_t updates() const {return updates_;}

  void submit(
    const rclcpp::Time & time, const JointValues & target, const JointValues & target_velocity,
    const JointValues & start, const JointValues & start_velocity, int64_t duration)
  {
    auto msg = std::make_shared<trajectory_msgs::msg::JointTrajectory>();
    msg->header.stamp = time;
    msg->joint_names = names_;
    // JTC writes its next-period sample. The explicit zero-time point defines
    // the spline boundary independently of the measured state for this cycle.
    auto & begin = msg->points.emplace_back();
    begin.positions.assign(start.begin(), start.end());
    begin.velocities.assign(start_velocity.begin(), start_velocity.end());
    auto & end = msg->points.emplace_back();
    end.positions.assign(target.begin(), target.end());
    end.velocities.assign(target_velocity.begin(), target_velocity.end());
    end.time_from_start = rclcpp::Duration::from_nanoseconds(duration);
    if (!validate_trajectory_msg(*msg)) {
      throw std::runtime_error("JTC rejected JointTrajectory");
    }
    add_new_trajectory_msg(msg);
  }

private:
  Names names_;
  uint64_t updates_ = 0;
};

class Cartesian final : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override
  {
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::InterfaceConfiguration command_interface_configuration() const override
  {
    Names names;
    for (size_t i = 0; i < PoseValues{}.size(); ++i) {names.push_back(pose_interface(i));}
    return {controller_interface::interface_configuration_type::INDIVIDUAL, names};
  }

  controller_interface::InterfaceConfiguration state_interface_configuration() const override
  {
    return {controller_interface::interface_configuration_type::NONE, {}};
  }

  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override
  {
    target_.reset();
    const auto names = command_interface_configuration().names;
    if (command_interfaces_.size() != names.size()) {
      return controller_interface::CallbackReturn::ERROR;
    }
    for (size_t i = 0; i < names.size(); ++i) {
      const auto it = std::find_if(
        command_interfaces_.begin(), command_interfaces_.end(),
        [&names, i](const auto & interface) {return interface.get_name() == names[i];});
      if (it == command_interfaces_.end()) {return controller_interface::CallbackReturn::ERROR;}
      interface_order_[i] = std::distance(command_interfaces_.begin(), it);
    }
    return controller_interface::CallbackReturn::SUCCESS;
  }

  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override
  {
    target_.reset();
    return controller_interface::CallbackReturn::SUCCESS;
  }

  void submit(const PoseValues & target) {target_ = target;}

  Result update(const rclcpp::Time &, const rclcpp::Duration &) override
  {
    if (switching) {return Result::OK;}
    if (!target_) {return Result::ERROR;}
    for (size_t i = 0; i < target_->size(); ++i) {
      if (!command_interfaces_[interface_order_[i]].set_value((*target_)[i])) {
        return Result::ERROR;
      }
    }
    ++updates_;
    return Result::OK;
  }

  uint64_t updates() const {return updates_;}

private:
  std::optional<PoseValues> target_;
  std::array<size_t, PoseValues{}.size()> interface_order_{};
  uint64_t updates_ = 0;
};

void set_clock(const rclcpp::Clock::SharedPtr & clock, const rclcpp::Time & time)
{
  if (rcl_enable_ros_time_override(clock->get_clock_handle()) != RCL_RET_OK ||
      rcl_set_ros_time_override(clock->get_clock_handle(), time.nanoseconds()) != RCL_RET_OK)
  {
    throw std::runtime_error("Could not set ROS simulation time");
  }
}

template<typename Values>
void read_values(std::istream & input, Values & values)
{
  for (auto & value : values) {
    if (!(input >> value) || !std::isfinite(value)) {
      throw std::runtime_error("Expected finite numeric values");
    }
  }
}

const char * mode_name(Mode mode)
{
  switch (mode) {
    case Mode::jtc: return "kdl-jtc";
    case Mode::osc: return "osc";
    default: return "off";
  }
}

const char * controller_name(Mode mode)
{
  return mode == Mode::osc ? osc_name : jtc_name;
}

struct Ownership
{
  Mode mode = Mode::off;
  size_t controllers = 0;
  size_t claimed = 0;
};

Ownership ownership(const controller_manager::ControllerManager & manager)
{
  Ownership result;
  for (const auto & spec : manager.get_loaded_controllers()) {
    result.claimed += spec.info.claimed_interfaces.size();
    if (spec.c->get_lifecycle_state().id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE) {
      ++result.controllers;
      result.mode = spec.info.name == osc_name ? Mode::osc : Mode::jtc;
    }
  }
  const auto expected_claims = result.mode == Mode::osc ? PoseValues{}.size() :
    result.mode == Mode::jtc ? 2 * JointValues{}.size() : 0;
  if (result.controllers > 1 || result.claimed != expected_claims || result.mode != ports().mode) {
    throw std::runtime_error("Controller claims and hardware mode disagree");
  }
  return result;
}

bool switch_mode(
  controller_manager::ControllerManager & manager, const std::string & request,
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  const auto before = ownership(manager);
  const bool both = request == "both";
  const auto wanted = request == "osc" ? Mode::osc :
    request == "kdl-jtc" ? Mode::jtc : Mode::off;
  if (both && before.mode != Mode::off) {
    throw std::runtime_error("The dual activation probe requires both controllers to be off");
  }
  Names start, stop;
  if (both) {
    start = {osc_name, jtc_name};
  } else if (before.mode != wanted) {
    if (before.mode != Mode::off) {stop.push_back(controller_name(before.mode));}
    if (wanted != Mode::off) {start.push_back(controller_name(wanted));}
  }

  bool ok = true;
  if (!start.empty() || !stop.empty()) {
    switching = true;
    auto switched = std::async(std::launch::async, [&manager, &start, &stop] {
      return manager.switch_controller(
        start, stop, controller_manager_msgs::srv::SwitchController::Request::STRICT,
        false, rclcpp::Duration(2, 0));
    });
    // Pump only the manager's activation/deactivation barrier. The controller
    // update bodies are paused and no hardware write or simulation tick runs.
    while (switched.wait_for(0ms) != std::future_status::ready) {
      manager.update(time, period);
      std::this_thread::sleep_for(1ms);
    }
    switching = false;
    ok = switched.get() == Result::OK;
  }

  const auto after = ownership(manager);
  if (after.mode != (ok ? wanted : before.mode) || (both && ok)) {
    throw std::runtime_error("Unexpected ownership after controller switch");
  }
  std::cout << "MODE " << mode_name(after.mode) << ' ' << ok << ' '
            << after.controllers << ' ' << after.claimed << std::endl;
  return ok;
}

template<typename Values>
void write_reference(const Values & values)
{
  for (const auto value : values) {
    if (!std::isfinite(value)) {throw std::runtime_error("Hardware returned an unset reference");}
    std::cout << ' ' << value;
  }
}

void run(const Names & names)
{
  std::string description;
  std::getline(std::cin, description);
  read_values(std::cin, ports().position);
  std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');

  auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  auto options = controller_manager::get_cm_node_options();
  options.append_parameter_override("update_rate", 500);
  options.append_parameter_override("use_sim_time", true);
  options.append_parameter_override("enforce_command_limits", false);
  controller_manager::ControllerManager manager(
    executor, description, true, "libero_controller_manager", "", options);
  auto controller = std::make_shared<Jtc>(names);
  auto cartesian = std::make_shared<Cartesian>();
  if (!manager.add_controller(controller, jtc_name, "phase11c/PositionVelocityJTC") ||
      manager.configure_controller(jtc_name) != Result::OK ||
      !manager.add_controller(cartesian, osc_name, "phase11c/CartesianPose") ||
      manager.configure_controller(osc_name) != Result::OK)
  {
    throw std::runtime_error("Could not configure LIBERO controllers");
  }

  const auto period = rclcpp::Duration::from_nanoseconds(period_ns);
  int64_t next_time = -1;
  uint64_t accepted = 0;
  std::cout << "READY" << std::endl;
  std::string line;
  while (std::getline(std::cin, line)) {
    std::istringstream packet(line);
    const auto is_switch = line.rfind("SWITCH ", 0) == 0;
    std::string keyword, requested;
    if (is_switch && (!(packet >> keyword >> requested) ||
        (requested != "osc" && requested != "kdl-jtc" && requested != "off" && requested != "both")))
    {
      throw std::runtime_error("Invalid controller mode");
    }
    int64_t stamp, duration = 0;
    if (!(packet >> stamp) || (!is_switch && !(packet >> duration)) ||
        stamp < 0 || duration < 0 || (next_time >= 0 && stamp != next_time))
    {
      throw std::runtime_error("Expected the next 2 ms simulation boundary");
    }
    read_values(packet, ports().position);
    read_values(packet, ports().velocity);

    const rclcpp::Time time(stamp, RCL_ROS_TIME);
    set_clock(manager.get_trigger_clock(), time);
    set_clock(controller->get_node()->get_clock(), time);
    manager.read(time, period);
    if (is_switch) {
      switch_mode(manager, requested, time, period);
      next_time = stamp;
      continue;
    }

    const auto mode = ports().mode;
    if (mode == Mode::off) {throw std::runtime_error("No active LIBERO controller");}
    if (duration > 0) {
      if (mode == Mode::osc) {
        PoseValues target;
        read_values(packet, target);
        cartesian->submit(target);
      } else {
        JointValues target, target_velocity, start, start_velocity;
        read_values(packet, target);
        read_values(packet, target_velocity);
        read_values(packet, start);
        read_values(packet, start_velocity);
        controller->submit(time, target, target_velocity, start, start_velocity, duration);
      }
      ++accepted;
    }
    std::string extra;
    if (packet >> extra) {throw std::runtime_error("Unexpected values after tick target");}
    const auto updates = [&] {return mode == Mode::osc ? cartesian->updates() : controller->updates();};
    const auto before = updates();
    if (manager.update(time, period) != Result::OK || updates() != before + 1) {
      throw std::runtime_error("LIBERO controller update failed");
    }
    manager.write(time, period);
    std::cout << "TICK " << stamp << ' ' << accepted << ' ' << mode_name(mode)
              << std::setprecision(17);
    if (mode == Mode::osc) {
      write_reference(ports().pose_reference);
    } else {
      write_reference(ports().joint_reference);
      write_reference(ports().joint_velocity_reference);
    }
    std::cout << std::endl;
    next_time = stamp + period_ns;
  }
  manager.shutdown_controllers();
}
}  // namespace phase11c

int main(int argc, char ** argv)
{
  if (argc != 8) {
    std::cerr << "Expected seven joint names\n";
    return 2;
  }
  try {
    rclcpp::init(1, argv);
    phase11c::run(phase11c::Names(argv + 1, argv + argc));
    rclcpp::shutdown();
  } catch (const std::exception & error) {
    std::cerr << "JTC bridge: " << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
}
