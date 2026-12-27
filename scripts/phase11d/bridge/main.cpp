#include "ports.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <dlfcn.h>
#include <future>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <unistd.h>

#include "controller_manager/controller_manager.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rcl/time.h"
#include "robot_state_publisher/robot_state_publisher.hpp"

namespace phase11d
{
using namespace std::chrono_literals;
using Result = controller_interface::return_type;
using Manager = controller_manager::ControllerManager;
using Executor = rclcpp::executors::SingleThreadedExecutor;
using Pose = geometry_msgs::msg::PoseStamped;
constexpr int64_t period_ns = 2'000'000;
constexpr auto controller_name = "crisp_osc";
constexpr auto controller_type = "crisp_controllers/CartesianController";
constexpr auto pose_topic = "/target_pose";

template<typename Function>
Function get_symbol(void * library, const char * name)
{
  auto address = dlsym(library, name);
  if (!address) {throw std::runtime_error(dlerror());}
  return reinterpret_cast<Function>(address);
}

class Trace
{
public:
  explicit Trace(const std::string & prefix)
  {
    auto path = prefix + "/lib/libcrisp_controllers.dylib";
    // Resolve diagnostics only from the copy loaded by ControllerManager.
    library_ = dlopen(path.c_str(), RTLD_NOLOAD | RTLD_NOW);
    if (!library_) {throw std::runtime_error(dlerror());}
    std::cerr << "CRISP pluginlib loaded " << path << '\n';
    callbacks = get_symbol<Count>(library_, "phase11d_target_callbacks");
    consumed = get_symbol<Count>(library_, "phase11d_target_consumed");
    osc = get_symbol<Count>(library_, "phase11d_osc_updates");
    components = get_symbol<Components>(library_, "phase11d_torque_components");
    set_armature = get_symbol<SetArmature>(library_, "phase11d_set_armature");
    applied_armature = get_symbol<Components>(library_, "phase11d_applied_armature");
  }

  ~Trace() {dlclose(library_);}

  using Count = uint64_t (*)();
  using Components = const double * (*)();
  using SetArmature = void (*)(const double *);
  Count callbacks;
  Count consumed;
  Count osc;
  Components components;
  SetArmature set_armature;
  Components applied_armature;

private:
  void * library_;
};

template<typename Values>
void read_values(std::istream & input, Values & values)
{
  for (auto & value : values) {
    if (!(input >> value) || !std::isfinite(value)) {
      throw std::runtime_error("Expected finite numeric values");
    }
  }
}

void check_end(std::istream & input)
{
  std::string extra;
  if (input >> extra) {throw std::runtime_error("Unexpected trailing values");}
}

void set_clock(const rclcpp::Clock::SharedPtr & clock, const rclcpp::Time & time)
{
  if (rcl_enable_ros_time_override(clock->get_clock_handle()) != RCL_RET_OK ||
      rcl_set_ros_time_override(clock->get_clock_handle(), time.nanoseconds()) != RCL_RET_OK)
  {
    throw std::runtime_error("Could not set ROS simulation time");
  }
}

void await_predicate(Executor & executor, const std::function<bool()> & predicate,
  const char * message)
{
  const auto deadline = std::chrono::steady_clock::now() + 3s;
  while (!predicate()) {
    if (std::chrono::steady_clock::now() >= deadline) {throw std::runtime_error(message);}
    executor.spin_once(1ms);
  }
}

void switch_controller(Manager & manager, bool start, const rclcpp::Time & time,
  const rclcpp::Duration & period)
{
  auto switched = std::async(std::launch::async, [&manager, start] {
    const Names requested{controller_name};
    return manager.switch_controller(start ? requested : Names{}, start ? Names{} : requested,
      controller_manager_msgs::srv::SwitchController::Request::STRICT, false,
      rclcpp::Duration(2, 0));
  });
  // Pump the manager's transition barrier, with no hardware write.
  while (switched.wait_for(0ms) != std::future_status::ready) {
    manager.update(time, period);
    std::this_thread::sleep_for(1ms);
  }
  if (switched.get() != Result::OK) {throw std::runtime_error("CRISP lifecycle switch failed");}
}

size_t verify_claims(const Manager & manager, bool active)
{
  const auto loaded = manager.get_loaded_controllers();
  if (loaded.size() != 1 || loaded.front().info.name != controller_name ||
      loaded.front().info.type != controller_type || ports().active != active)
  {
    throw std::runtime_error("Unexpected controller ownership");
  }
  const auto & spec = loaded.front();
  const auto state = active ? lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE :
    lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE;
  const auto claimed = spec.info.claimed_interfaces;
  const auto expected = active ? efforts() : Names{};
  if (spec.c->get_lifecycle_state().id() != state ||
      !std::is_permutation(claimed.begin(), claimed.end(), expected.begin(), expected.end()))
  {
    throw std::runtime_error("CRISP lifecycle or effort claims mismatch");
  }
  return claimed.size();
}

void report_torques(const Trace & trace, int64_t stamp)
{
  const auto values = trace.components();
  std::ostringstream log;
  log.precision(17);
  log << "CRISP_SAMPLE stamp_ns=" << stamp << " osc_updates=" << trace.osc()
      << " targets_consumed=" << trace.consumed();
  const std::array<const char *, 4> names{"task", "nullspace", "gravity", "coriolis"};
  for (size_t group = 0; group < names.size(); ++group) {
    log << ' ' << names[group] << '=';
    for (size_t axis = 0; axis < 7; ++axis) {
      if (axis) {log << ',';}
      log << values[group * 7 + axis];
    }
  }
  std::cerr << log.str() << '\n';
}

void run(FILE * output, const std::string & prefix)
{
  std::string urdf, line;
  if (!std::getline(std::cin, urdf) || !std::getline(std::cin, line)) {
    throw std::runtime_error("Expected a one-line URDF and initial q,dq,armature");
  }
  std::istringstream initial(line);
  read_values(initial, ports().position);
  read_values(initial, ports().velocity);
  JointValues armature;
  read_values(initial, armature);
  check_end(initial);
  if (std::any_of(armature.begin(), armature.end(), [](double value) {return value < 0;})) {
    throw std::runtime_error("Expected nonnegative armature");
  }

  auto executor = std::make_shared<Executor>();
  auto description_node = std::make_shared<robot_state_publisher::RobotStatePublisher>(
    rclcpp::NodeOptions().append_parameter_override("robot_description", urdf));
  executor->add_node(description_node);
  auto publisher = description_node->create_publisher<Pose>(pose_topic, rclcpp::QoS(1));

  auto options = controller_manager::get_cm_node_options();
  options.append_parameter_override("update_rate", 500);
  options.append_parameter_override("use_sim_time", true);
  options.append_parameter_override("enforce_command_limits", false);
  options.append_parameter_override(std::string(controller_name) + ".params_file",
    prefix + "/share/phase11d_crisp_bridge/controller.yaml");
  Manager manager(executor, urdf, true, "controller_manager", "", options);
  auto controller = manager.load_controller(controller_name, controller_type);
  if (!controller) {throw std::runtime_error("Could not load the CRISP plugin");}
  Trace trace(prefix);
  trace.set_armature(armature.data());

  // Configuration synchronously queries the RSP parameter service. While it waits,
  // spin the service and controller client on the one executor.
  auto configured = std::async(std::launch::async, [&manager] {
    return manager.configure_controller(controller_name);
  });
  await_predicate(*executor, [&] {return configured.wait_for(0ms) == std::future_status::ready;},
    "CRISP configuration timed out");
  if (configured.get() != Result::OK) {throw std::runtime_error("Could not configure CRISP");}
  verify_claims(manager, false);
  const auto applied_armature = trace.applied_armature();
  if (!applied_armature || !std::equal(armature.begin(), armature.end(), applied_armature)) {
    throw std::runtime_error("Running Pinocchio model armature does not match simulation input");
  }

  auto node = controller->get_node();
  const auto operational = node->get_parameter("use_operational_space").as_bool();
  const auto stopped = node->get_parameter("stop_commands").as_bool();
  const auto gravity = node->get_parameter("use_gravity_compensation").as_bool();
  const auto coriolis = node->get_parameter("use_coriolis_compensation").as_bool();
  if (!operational || stopped || !gravity || !coriolis ||
      node->get_parameter("end_effector_frame").as_string() != "control_point" ||
      node->get_parameter("joints").as_string_array() != joints())
  {
    throw std::runtime_error("Running CRISP parameters do not match the effort bridge");
  }
  await_predicate(*executor, [&] {
    return publisher->get_subscription_count() == 1 && node->count_publishers(pose_topic) == 1;
  }, "Expected one target_pose publisher and one subscriber");

  const auto period = rclcpp::Duration::from_nanoseconds(period_ns);
  rclcpp::Time time(0, 1, RCL_ROS_TIME);
  set_clock(manager.get_trigger_clock(), time);
  set_clock(node->get_clock(), time);
  manager.read(time, period);
  switch_controller(manager, true, time, period);
  std::cerr << "CRISP_READY state=active rate_hz=500 command_claims=" << verify_claims(manager, true)
            << " use_operational_space=true stop_commands=false gravity=true coriolis=true"
            << " target_topic=" << pose_topic << " target_publishers=1"
            << " robot_description_node=" << description_node->get_fully_qualified_name()
            << " base=arm_base end_effector=control_point";
  std::ostringstream parameters;
  parameters.precision(17);
  for (auto type : {"pos", "rot"}) {
    parameters << " kp_" << type << '=';
    for (auto axis : {"x", "y", "z"}) {
      if (axis != std::string("x")) {parameters << ',';}
      parameters << node->get_parameter(std::string("task.k_") + type + '_' + axis).as_double();
    }
  }
  parameters << " armature_kg_m2=";
  for (size_t i = 0; i < armature.size(); ++i) {
    if (i) {parameters << ',';}
    parameters << applied_armature[i];
  }
  std::cerr << parameters.str() << '\n';

  const auto osc_begin = trace.osc();
  int64_t next_time = -1;
  uint64_t ticks = 0;
  uint64_t accepted = 0;
  std::fprintf(output, "READY\n");
  bool stop_requested = false;
  while (std::getline(std::cin, line)) {
    if (line == "STOP") {
      stop_requested = true;
      break;
    }

    std::istringstream packet(line);
    int64_t stamp;
    int has_target;
    if (!(packet >> stamp >> has_target) || stamp <= period_ns ||
        (next_time >= 0 && stamp != next_time) || (has_target != 0 && has_target != 1))
    {
      throw std::runtime_error("Expected the next 2 ms simulation boundary and 0/1 target flag");
    }
    read_values(packet, ports().position);
    read_values(packet, ports().velocity);
    time = rclcpp::Time(stamp, RCL_ROS_TIME);
    set_clock(manager.get_trigger_clock(), time);
    set_clock(node->get_clock(), time);
    manager.read(time, period);

    if (has_target) {
      std::array<double, 7> target;
      read_values(packet, target);
      check_end(packet);
      const double norm = std::hypot(std::hypot(target[3], target[4]),
        std::hypot(target[5], target[6]));
      if (std::abs(norm - 1.0) > 1e-6 || node->count_publishers(pose_topic) != 1) {
        throw std::runtime_error("Expected a unit quaternion and one target publisher");
      }
      Pose msg;
      msg.header.stamp = time;
      msg.header.frame_id = "arm_base";
      msg.pose.position.x = target[0];
      msg.pose.position.y = target[1];
      msg.pose.position.z = target[2];
      msg.pose.orientation.x = target[3];
      msg.pose.orientation.y = target[4];
      msg.pose.orientation.z = target[5];
      msg.pose.orientation.w = target[6];
      const auto before = trace.callbacks();
      publisher->publish(msg);
      await_predicate(*executor, [&] {return trace.callbacks() == before + 1;},
        "CRISP did not accept target_pose before the tick");
      ++accepted;
    } else {
      check_end(packet);
    }

    if (manager.update(time, period) != Result::OK ||
        trace.osc() != osc_begin + ticks + 1 || trace.consumed() != accepted)
    {
      throw std::runtime_error("CRISP did not execute one OSC update with the expected target");
    }
    manager.write(time, period);
    if (std::any_of(ports().effort.begin(), ports().effort.end(),
        [](double effort) {return !std::isfinite(effort);}))
    {
      throw std::runtime_error("Hardware returned non-finite effort");
    }
    if (ticks == 0 || (has_target && accepted <= 3)) {report_torques(trace, stamp);}

    std::fprintf(output, "TICK %lld %llu", static_cast<long long>(stamp),
      static_cast<unsigned long long>(accepted));
    for (double effort : ports().effort) {std::fprintf(output, " %.17g", effort);}
    std::fprintf(output, "\n");
    next_time = stamp + period_ns;
    ++ticks;
  }

  const auto osc_updates = trace.osc() - osc_begin;
  switch_controller(manager, false, time, period);
  const auto remaining = verify_claims(manager, false);
  if (!manager.shutdown_controllers()) {throw std::runtime_error("CRISP shutdown failed");}
  if (stop_requested) {
    std::fprintf(output, "STOPPED %llu %llu %zu\n", static_cast<unsigned long long>(ticks),
      static_cast<unsigned long long>(osc_updates), remaining);
  }
}
}  // namespace phase11d

int main(int argc, char ** argv)
{
  if (argc != 2) {
    std::cerr << "Expected the isolated phase11d install prefix\n";
    return 2;
  }
  // Reserve stdout for the pipe and send all ROS/library output to stderr.
  const int protocol_fd = dup(STDOUT_FILENO);
  if (protocol_fd < 0 || dup2(STDERR_FILENO, STDOUT_FILENO) < 0) {return 2;}
  std::unique_ptr<FILE, decltype(&fclose)> output(fdopen(protocol_fd, "w"), &fclose);
  if (!output || setvbuf(output.get(), nullptr, _IOLBF, 0) != 0) {return 2;}

  try {
    rclcpp::init(1, argv);
    phase11d::run(output.get(), argv[1]);
    rclcpp::shutdown();
  } catch (const std::exception & error) {
    std::cerr << "CRISP bridge: " << error.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
}
