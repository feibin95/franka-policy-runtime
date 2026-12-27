// Share V2 timing and feedback across the upstream JTC and Forward command controllers.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#ifdef __APPLE__
#include <time.h>
#endif

#include "forward_command_controller/forward_command_controller.hpp"
#include "joint_trajectory_controller/joint_trajectory_controller.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "realtime_tools/realtime_publisher.hpp"
#include "robot_policy_interfaces/msg/execution_feedback.hpp"
#include "robot_policy_interfaces/msg/timed_trajectory.hpp"
#include "robot_policy_interfaces/srv/set_motion.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"

namespace single_axis_control
{
using Forward = forward_command_controller::ForwardCommandController;
using Jtc = joint_trajectory_controller::JointTrajectoryController;
using Path = robot_policy_interfaces::msg::TimedTrajectory;
using Feedback = robot_policy_interfaces::msg::ExecutionFeedback;
using Motion = robot_policy_interfaces::srv::SetMotion;
using Trigger = std_srvs::srv::Trigger;
using JointPath = trajectory_msgs::msg::JointTrajectory;
using Callback = controller_interface::CallbackReturn;
using Result = controller_interface::return_type;
using namespace std::chrono_literals;

constexpr int64_t step_ns = 10'000'000;

static int64_t steady_ns()
{
#ifdef __APPLE__
  // CPython time.monotonic_ns() uses mach_absolute_time, excluding system sleep.
  // Darwin's libc++ steady_clock includes sleep, so their epochs can differ.
  return clock_gettime_nsec_np(CLOCK_UPTIME_RAW);
#else
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
#endif
}

// The anchor only becomes known at activation. Give JTC position and velocity at
// every knot, without acceleration. JTC performs all intermediate interpolation.
static JointPath::SharedPtr make_path(double anchor, const Path * targets, bool effort)
{
  auto path = std::make_shared<JointPath>();
  path->joint_names = {"axis"};
  auto & points = path->points;
  points.resize(1 + (targets ? targets->times.size() : 0));
  for (size_t i = 0; i < points.size(); ++i) {
    points[i].positions = {i == 0 ? anchor : targets->positions[i - 1]};
    points[i].velocities = {0.0};
    if (effort) {points[i].effort = {0.0};}
    if (i > 0) {
      points[i].time_from_start = rclcpp::Duration::from_nanoseconds(
        std::llround(targets->times[i - 1] * 1e9));
    }
  }
  if (targets) {
    for (size_t i = 0; i < points.size(); ++i) {
      const auto & a = points[i == 0 ? 0 : i - 1];
      const auto & b = points[std::min(i + 1, points.size() - 1)];
      const double dt = (rclcpp::Duration(b.time_from_start) -
                         rclcpp::Duration(a.time_from_start)).seconds();
      points[i].velocities[0] = (b.positions[0] - a.positions[0]) / dt;
    }
  }
  return path;
}

// A JTC receives the whole path once. Its command interface determines whether
// it writes the spline position or a closed-loop velocity or effort command.
class JtcAdapter : public Jtc
{
public:
  Callback on_configure(const rclcpp_lifecycle::State & state) override
  {
    if (Jtc::on_configure(state) != Callback::SUCCESS ||
        params_.joints != std::vector<std::string>{"axis"} ||
        params_.state_interfaces != std::vector<std::string>{"position", "velocity"} ||
        params_.command_interfaces.size() != 1 ||
        !(has_position_command_interface_ || (use_closed_loop_pid_adapter_ &&
        (has_effort_command_interface_ || has_velocity_command_interface_)))) {
      RCLCPP_ERROR(get_node()->get_logger(), "Expected a single-axis position, velocity or effort JTC");
      return Callback::ERROR;
    }
    // V2 owns the trajectory. Do not leave a second command source connected.
    joint_command_subscriber_.reset();
    action_server_.reset();
    return Callback::SUCCESS;
  }

protected:
  bool install(double anchor, const Path * path)
  {
    auto trajectory = make_path(anchor, path, has_effort_command_interface_);
    if (!validate_trajectory_msg(*trajectory)) {return false;}
    add_new_trajectory_msg(trajectory);
    return true;
  }

  Result control(const rclcpp::Time & time, const Path *, int64_t, size_t)
  {
    return Jtc::update(time, rclcpp::Duration::from_nanoseconds(step_ns));
  }

  double reference_position() const {return command_next_.positions[0];}
  double reference_velocity() const {return command_next_.velocities[0];}
};

// Forward accepts only the position due on this tick. The V2 adapter owns the
// timestamps. Keep the previous command between deadlines, without interpolation.
class ForwardAdapter : public Forward
{
public:
  Callback on_configure(const rclcpp_lifecycle::State & state) override
  {
    if (Forward::on_configure(state) != Callback::SUCCESS ||
        command_interface_types_ != std::vector<std::string>{"axis/position"}) {
      RCLCPP_ERROR(get_node()->get_logger(), "Expected Forward on axis/position");
      return Callback::ERROR;
    }
    joints_command_subscriber_.reset();
    command_.data.resize(1);
    return Callback::SUCCESS;
  }

protected:
  bool install(double anchor, const Path *)
  {
    target_ = anchor;
    return true;
  }

  Result control(const rclcpp::Time & time, const Path * path, int64_t elapsed, size_t next)
  {
    // write() advances the plant to the end of this interval.
    if (path && next < path->times.size() &&
        elapsed + step_ns >= std::llround(path->times[next] * 1e9)) {
      target_ = path->positions[next];
    }
    command_.data[0] = target_;
    if (!rt_command_.try_set(command_)) {return Result::ERROR;}
    return Forward::update(time, rclcpp::Duration::from_nanoseconds(step_ns));
  }

  double reference_position() const {return target_;}
  double reference_velocity() const {return 0.0;}

private:
  double target_ = 0.0;
  forward_command_controller::CmdType command_{};
};

// One protocol for all variants. The controller manager assigns INDIVIDUAL
// interfaces in the requested order. Effort state is the force actually applied
// by the plant, including when the command sent to the driver was in metres.
template<class Backend>
class TimedController final : public Backend
{
public:
  controller_interface::InterfaceConfiguration state_interface_configuration() const override
  {
    return {controller_interface::interface_configuration_type::INDIVIDUAL,
            {"axis/position", "axis/velocity", "axis/effort"}};
  }

  Callback on_init() override
  {
    if (Backend::on_init() != Callback::SUCCESS) {return Callback::ERROR;}
    task_mode_ = this->template auto_declare<bool>("task_mode", false);
    return Callback::SUCCESS;
  }

  Callback on_configure(const rclcpp_lifecycle::State & state) override
  {
    if (Backend::on_configure(state) != Callback::SUCCESS || this->get_update_rate() != 100) {
      return Callback::ERROR;
    }
    rclcpp_lifecycle::LifecycleNode::SharedPtr node = this->get_node();
    feedback_ = std::make_unique<realtime_tools::RealtimePublisher<Feedback>>(
      node, "/robot/execution_feedback", rclcpp::QoS(256));
    heartbeat_ = node->create_subscription<std_msgs::msg::Empty>(
      "/policy/heartbeat", 1, [this](std_msgs::msg::Empty::ConstSharedPtr) {
        last_heartbeat_ = steady_ns();
      });
    trajectory_ = node->create_subscription<Path>(
      "/policy/trajectory", 10, [this](Path::ConstSharedPtr msg) {
        if (!valid(*msg)) {return;}
        std::lock_guard<std::mutex> lock(mutex_);
        incoming_ = msg;
      });
    if (task_mode_) {
      fault_ = rclcpp::create_publisher<std_msgs::msg::String>(node, "/robot/fault", 10);
      fault_timer_ = node->create_wall_timer(20ms, [this] {
        const auto reason = pending_fault_.exchange(nullptr);
        if (reason) {
          std_msgs::msg::String msg;
          msg.data = reason;
          fault_->publish(msg);
        }
      });
      motion_ = node->create_service<Motion>(
        "/scheduler/set_motion",
        [this](Motion::Request::SharedPtr req, Motion::Response::SharedPtr res) {
          res->first_tick = switch_at_boundary(req->active ? Mode::run : Mode::hold);
        });
    } else {
      auto begin = [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr reply) {
        reply->success = last_heartbeat_ != 0 && trajectory_->get_publisher_count() > 0 &&
          this->get_node()->count_subscribers("/robot/execution_feedback") > 0 &&
          switch_at_boundary(Mode::run) != 0;
        reply->message = reply->success ? "Started" : "Waiting for Policy";
      };
      start_ = node->create_service<Trigger>("/scheduler/start", begin);
      reset_ = node->create_service<Trigger>("/scheduler/reset", begin);
    }
    stop_ = node->create_service<Trigger>(
      "/scheduler/stop", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
        res->success = switch_at_boundary(task_mode_ ? Mode::abort : Mode::hold) != 0;
        res->message = res->success ? "Holding position" : "Control tick timeout";
      });
    return Callback::SUCCESS;
  }

  Result update(const rclcpp::Time & time, const rclcpp::Duration &) override
  {
    // read() has just exposed the result of the previous write(). Report that
    // interval before switching, using the end-of-interval reference.
    const auto x = this->state_interfaces_[0].get_optional().value();
    if (started_) {report(x);}
    receive(x);
    if (task_mode_ && active_ && steady_ns() - last_heartbeat_ >= 2'000'000'000LL) {
      change_mode(Mode::abort, x);
      pending_fault_ = "Policy 心跳超时";
    }
    // Preserve the original last segment's one-sided slope. Exactly at its
    // endpoint switch to a stationary reference, even if no new batch arrived.
    if (path_ && consumed_ == path_->times.size() && !holding_end_) {
      this->install(path_->positions.back(), nullptr);
      holding_end_ = true;
    }
    // Controller Manager owns cadence. The simulated plant always advances by
    // exactly 10 ms, so advance JTC on the same clock despite host jitter.
    return this->control(time, path_.get(), elapsed_, consumed_);
  }

private:
  enum class Mode {none, run, hold, abort};

  bool valid(const Path & p) const
  {
    if (!p.chunk_id || p.times.empty() || p.times.size() != p.positions.size() ||
        p.times.size() > 50 || p.source_offset > UINT32_MAX - (p.times.size() - 1)) {
      return false;
    }
    int64_t previous = 0;
    for (size_t i = 0; i < p.times.size(); ++i) {
      if (!std::isfinite(p.positions[i]) || !std::isfinite(p.times[i]) ||
          p.times[i] <= 0 || p.times[i] > INT32_MAX) {return false;}
      auto ns = std::llround(p.times[i] * 1e9);
      if (ns <= previous) {return false;}
      previous = ns;
    }
    return true;
  }

  uint64_t switch_at_boundary(Mode mode)
  {
    // Only the service thread waits. The update thread never waits for ROS.
    std::unique_lock<std::mutex> lock(mutex_);
    requested_ = mode;
    if (!ready_.wait_for(lock, 500ms, [this] {return requested_ == Mode::none;})) {
      requested_ = Mode::none;
      return 0;
    }
    return reply_;
  }

  void change_mode(Mode mode, double x)
  {
    started_ = true;
    active_ = mode == Mode::run;
    aborted_ = mode == Mode::abort;
    first_tick_ = active_ ? tick_ + 1 : 0;
    if (active_ && !last_heartbeat_) {last_heartbeat_ = steady_ns();}
    path_.reset();
    elapsed_ = consumed_ = total_ = 0;
    this->install(x, nullptr);
  }

  void receive(double x)
  {
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    if (!lock) {return;}
    if (requested_ != Mode::none) {
      incoming_.reset();
      if (!aborted_) {
        change_mode(requested_, x);
        if (aborted_) {pending_fault_ = "收到紧急停止请求";}
      }
      reply_ = aborted_ && requested_ != Mode::abort ? 0 : tick_ + 1;
      requested_ = Mode::none;
      ready_.notify_one();
      return;
    }
    auto path = std::move(incoming_);
    lock.unlock();
    if (!path || !active_ || path->request_id < first_tick_ || path->request_id > tick_ ||
        (path_ && path->request_id <= path_->request_id) || path->expected_count != total_) {
      return;
    }
    const auto now = static_cast<uint64_t>(this->get_node()->now().nanoseconds());
    if (path->observation_id > now || now - path->observation_id >= 3'000'000'000ULL) {return;}
    if (!this->install(x, path.get())) {return;}
    path_ = path;
    elapsed_ = consumed_ = 0;
    holding_end_ = false;
  }

  void report(double x)
  {
    Feedback f;
    f.control_tick = ++tick_;
    f.motion_start_tick = first_tick_;
    f.timestamp = this->get_node()->now();
    f.executed_monotonic_ns = steady_ns();
    if (path_) {
      f.action_count = path_->times.size();
      f.chunk_id = path_->chunk_id;
      f.request_id = path_->request_id;
      f.observation_id = path_->observation_id;
      if (consumed_ < f.action_count) {elapsed_ += step_ns;}
      while (consumed_ < f.action_count &&
             elapsed_ >= std::llround(path_->times[consumed_] * 1e9)) {
        ++consumed_;
        ++total_;
      }
      f.trajectory_time_s = std::min(elapsed_ * 1e-9, path_->times.back());
      f.remaining_time_s = path_->times.back() - f.trajectory_time_s;
      f.source_index = path_->source_offset + (consumed_ ? consumed_ - 1 : 0);
    }
    f.executed_count = consumed_;
    f.total_executed_count = total_;
    f.remaining_count = f.action_count - f.executed_count;
    f.waiting_for_chunk = active_ && f.remaining_count == 0;
    f.position = x;
    f.velocity = this->state_interfaces_[1].get_optional().value();
    f.reference_position = this->reference_position();
    f.reference_velocity = f.remaining_count ? this->reference_velocity() : 0.0;
    f.position_error = f.reference_position - f.position;
    f.velocity_error = f.reference_velocity - f.velocity;
    f.force = this->state_interfaces_[2].get_optional().value();
    feedback_->try_publish(f);
  }

  bool task_mode_{false}, started_{false}, active_{false}, aborted_{false}, holding_end_{false};
  uint64_t tick_{0}, first_tick_{0}, total_{0}, reply_{0};
  int64_t elapsed_{0};
  uint32_t consumed_{0};
  std::atomic<int64_t> last_heartbeat_{0};
  std::atomic<const char *> pending_fault_{nullptr};
  Path::ConstSharedPtr incoming_, path_;
  std::mutex mutex_;
  std::condition_variable ready_;
  Mode requested_{Mode::none};
  std::unique_ptr<realtime_tools::RealtimePublisher<Feedback>> feedback_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr fault_;
  rclcpp::TimerBase::SharedPtr fault_timer_;
  rclcpp::Subscription<Path>::SharedPtr trajectory_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr heartbeat_;
  rclcpp::Service<Motion>::SharedPtr motion_;
  rclcpp::Service<Trigger>::SharedPtr start_, reset_, stop_;
};

using TimedTrajectoryController = TimedController<JtcAdapter>;
using TimedForwardController = TimedController<ForwardAdapter>;
}  // namespace single_axis_control

PLUGINLIB_EXPORT_CLASS(single_axis_control::TimedTrajectoryController,
                       controller_interface::ControllerInterface)
PLUGINLIB_EXPORT_CLASS(single_axis_control::TimedForwardController,
                       controller_interface::ControllerInterface)
