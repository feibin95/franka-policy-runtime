#include <rclcpp/rclcpp.hpp>
#include <robot_vla_interfaces/msg/action_chunk.hpp>
#include <robot_vla_interfaces/msg/observation.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/int64.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>

using namespace std::chrono_literals;
using Observation = robot_vla_interfaces::msg::Observation;
using ObservationKey = robot_vla_interfaces::msg::ObservationKey;
using Chunk = robot_vla_interfaces::msg::ActionChunk;
using SteadyClock = std::chrono::steady_clock;
using Key = std::tuple<uint64_t, uint64_t, int32_t, uint32_t>;

static volatile std::sig_atomic_t interrupted = 0;

static void signal_handler(int) {
  interrupted = 1;
}

static double seconds(SteadyClock::duration duration) {
  return std::chrono::duration<double>(duration).count();
}

static Key key(const ObservationKey &source) {
  return {source.generation, source.observation_id,
          source.captured_at.sec, source.captured_at.nanosec};
}

static double age(const ObservationKey &source) {
  const auto now = std::chrono::system_clock::now().time_since_epoch();
  const double now_seconds = std::chrono::duration<double>(now).count();
  const double captured_seconds = source.captured_at.sec + source.captured_at.nanosec / 1e9;
  return now_seconds - captured_seconds;
}

static std::string format_key(const Key &k) {
  return "(" + std::to_string(std::get<0>(k)) + ", " +
         std::to_string(std::get<1>(k)) + ", " +
         std::to_string(std::get<2>(k)) + ", " +
         std::to_string(std::get<3>(k)) + ")";
}

class Guard : public rclcpp::Node {
 public:
  Guard(double response_timeout, double max_age, double heartbeat_timeout)
      : Node("v2_guard"), response_timeout_(response_timeout),
        max_age_(max_age), heartbeat_timeout_(heartbeat_timeout) {
    command_ = create_publisher<Chunk>("/v2/command", 10);
    permit_ = create_publisher<std_msgs::msg::Int64>("/v2/permit", 10);
    observation_ = create_subscription<Observation>(
        "/v2/observation", 10,
        [this](Observation::ConstSharedPtr message) { on_observation(*message); });
    proposal_ = create_subscription<Chunk>(
        "/v2/proposed", 10,
        [this](Chunk::ConstSharedPtr message) { on_proposal(*message); });
    heartbeat_ = create_subscription<std_msgs::msg::Empty>(
        "/v2/heartbeat", 10,
        [this](std_msgs::msg::Empty::ConstSharedPtr, const rclcpp::MessageInfo &info) {
          on_heartbeat(info);
        });
    reset_ = create_service<std_srvs::srv::Trigger>(
        "/v2/reset",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
          on_reset(*response);
        });
    refresh_timer_ = create_wall_timer(200ms, [this] { refresh(); });
    watchdog_timer_ = create_wall_timer(50ms, [this] { watchdog(); });
    RCLCPP_INFO(get_logger(), "GUARD_STATE state=STOPPED reason=STARTUP");
  }

  void stop(const char *reason) {
    if (!running_) {
      return;
    }
    running_ = false;
    pending_since_.reset();
    early_.clear();
    publish_permit();
    RCLCPP_WARN(get_logger(), "GUARD_STATE state=STOPPED reason=%s", reason);
  }

 private:
  void publish_permit() {
    std_msgs::msg::Int64 message;
    message.data = running_ ? static_cast<int64_t>(generation_) : 0;
    permit_->publish(message);
  }

  bool check_heartbeat(SteadyClock::time_point now) {
    if (!heartbeat_seen_ || seconds(now - heartbeat_at_) >= heartbeat_timeout_) {
      stop("HEARTBEAT_TIMEOUT");
      return false;
    }
    return true;
  }

  void on_heartbeat(const rclcpp::MessageInfo &info) {
    const auto now = SteadyClock::now();
    check_heartbeat(now);

    // A queued DDS sample is not a fresh heartbeat merely because it arrived now.
    const auto stamp = info.get_rmw_message_info().source_timestamp;
    const auto wall_now = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    const double elapsed = static_cast<double>(wall_now - stamp) / 1e9;
    if (stamp <= last_heartbeat_stamp_ || elapsed < 0 || elapsed >= heartbeat_timeout_) {
      return;
    }
    last_heartbeat_stamp_ = stamp;
    heartbeat_at_ = now - std::chrono::duration_cast<SteadyClock::duration>(
        std::chrono::duration<double>(elapsed));
    heartbeat_seen_ = true;
  }

  void on_reset(std_srvs::srv::Trigger::Response &response) {
    if (!check_heartbeat(SteadyClock::now())) {
      response.success = false;
      response.message = "Policy heartbeat unavailable";
      return;
    }
    const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::system_clock::now().time_since_epoch()).count();
    generation_ = std::max(static_cast<uint64_t>(now_ns), generation_ + 1);
    pending_since_.reset();
    early_.clear();
    latest_.reset();
    running_ = true;
    publish_permit();
    response.success = true;
    response.message = "RUNNING generation=" + std::to_string(generation_);
    RCLCPP_INFO(get_logger(), "GUARD_STATE state=RUNNING reason=RESET generation=%llu",
                static_cast<unsigned long long>(generation_));
  }

  void refresh() {
    check_heartbeat(SteadyClock::now());
    publish_permit();
  }

  bool invalid(const ObservationKey &source, double source_age) const {
    if (source_age < 0 || source_age > max_age_ || source.captured_at.sec < 0 ||
        source.captured_at.nanosec >= 1000000000u) {
      return true;
    }
    const auto captured_ns = static_cast<uint64_t>(source.captured_at.sec) * 1000000000ULL +
                             source.captured_at.nanosec;
    return captured_ns <= generation_;
  }

  void on_observation(const Observation &message) {
    if (!running_ || !check_heartbeat(SteadyClock::now())) {
      return;
    }
    const auto k = key(message.source);
    if (std::get<0>(k) != generation_ || (latest_ && k == *latest_)) {
      return;
    }
    const double source_age = age(message.source);
    if (invalid(message.source, source_age)) {
      RCLCPP_WARN(get_logger(), "OBSERVATION_REJECTED reason=INVALID_OR_EXPIRED key=%s age_s=%.3f",
                  format_key(k).c_str(), source_age);
      return;
    }
    const auto id = std::get<1>(k);
    if (latest_ && (id < std::get<1>(*latest_) ||
                    (id == std::get<1>(*latest_) && k != *latest_))) {
      RCLCPP_WARN(get_logger(), "OBSERVATION_REJECTED reason=OUT_OF_ORDER_OR_STAMP_MISMATCH key=%s",
                  format_key(k).c_str());
      return;
    }
    if (!latest_ || id > std::get<1>(*latest_)) {
      latest_ = k;
      // Once a newer observation is accepted, older work cannot be forwarded.
      for (auto it = early_.begin(); it != early_.end();) {
        if (std::get<1>(it->first) < id ||
            (std::get<1>(it->first) == id && it->first != k)) {
          it = early_.erase(it);
        } else {
          ++it;
        }
      }
    }
    const auto now = SteadyClock::now();
    pending_since_ = now;
    const auto it = early_.find(k);
    if (it != early_.end()) {
      const auto item = it->second;
      early_.erase(it);
      if (seconds(now - item.first) <= response_timeout_) {
        on_proposal(item.second);
      }
    }
  }

  void on_proposal(const Chunk &message) {
    const auto k = key(message.source);
    const auto label = format_key(k);
    if (std::get<0>(k) != generation_) {
      RCLCPP_WARN(get_logger(), "ACTION_REJECTED reason=OLD_OR_UNKNOWN_GENERATION key=%s current_generation=%llu",
                  label.c_str(), static_cast<unsigned long long>(generation_));
      return;
    }
    if (!running_ || !check_heartbeat(SteadyClock::now())) {
      RCLCPP_WARN(get_logger(), "ACTION_REJECTED reason=STOPPED key=%s", label.c_str());
      return;
    }
    const auto id = std::get<1>(k);
    if (latest_ && (id < std::get<1>(*latest_) ||
                    (id == std::get<1>(*latest_) && k != *latest_))) {
      RCLCPP_WARN(get_logger(), "ACTION_REJECTED reason=OUT_OF_ORDER_OR_STAMP_MISMATCH key=%s",
                  label.c_str());
      return;
    }
    if (latest_ && k == *latest_ && !pending_since_) {
      RCLCPP_WARN(get_logger(), "ACTION_REJECTED reason=ALREADY_FINISHED key=%s", label.c_str());
      return;
    }
    const double source_age = age(message.source);
    if (invalid(message.source, source_age)) {
      RCLCPP_WARN(get_logger(), "ACTION_REJECTED reason=INVALID_OR_EXPIRED key=%s age_s=%.3f",
                  label.c_str(), source_age);
      stop("ACTION_EXPIRED");
      return;
    }
    bool valid = !message.actions.empty();
    for (const auto &action : message.actions) {
      for (const auto value : action.values) {
        valid = valid && std::isfinite(value);
      }
    }
    if (!valid) {
      RCLCPP_WARN(get_logger(), "ACTION_REJECTED reason=INVALID_VALUES key=%s", label.c_str());
      stop("INVALID_VALUES");
      return;
    }
    const auto now = SteadyClock::now();
    if (!latest_ || k != *latest_) {
      early_.try_emplace(k, now, message);
      return;
    }
    const double elapsed = seconds(now - *pending_since_);
    if (elapsed >= response_timeout_) {
      RCLCPP_WARN(get_logger(), "RESPONSE_TIMEOUT key=%s elapsed_s=%.3f", label.c_str(), elapsed);
      stop("RESPONSE_TIMEOUT");
      return;
    }
    pending_since_.reset();
    command_->publish(message);
    RCLCPP_INFO(get_logger(), "ACTION_FORWARDED key=%s elapsed_s=%.3f age_s=%.3f count=%zu",
                label.c_str(), elapsed, source_age, message.actions.size());
  }

  void watchdog() {
    const auto now = SteadyClock::now();
    if (!check_heartbeat(now) || !running_) {
      return;
    }
    if (pending_since_) {
      const double elapsed = seconds(now - *pending_since_);
      if (elapsed >= response_timeout_) {
        RCLCPP_WARN(get_logger(), "RESPONSE_TIMEOUT key=%s elapsed_s=%.3f",
                    format_key(*latest_).c_str(), elapsed);
        stop("RESPONSE_TIMEOUT");
        return;
      }
    }
    for (auto it = early_.begin(); it != early_.end();) {
      if (seconds(now - it->second.first) >= response_timeout_) {
        it = early_.erase(it);
      } else {
        ++it;
      }
    }
  }

  double response_timeout_;
  double max_age_;
  double heartbeat_timeout_;
  uint64_t generation_ = 0;
  bool running_ = false;
  bool heartbeat_seen_ = false;
  SteadyClock::time_point heartbeat_at_;
  int64_t last_heartbeat_stamp_ = 0;
  std::optional<SteadyClock::time_point> pending_since_;
  std::map<Key, std::pair<SteadyClock::time_point, Chunk>> early_;
  std::optional<Key> latest_;
  rclcpp::Publisher<Chunk>::SharedPtr command_;
  rclcpp::Publisher<std_msgs::msg::Int64>::SharedPtr permit_;
  rclcpp::Subscription<Observation>::SharedPtr observation_;
  rclcpp::Subscription<Chunk>::SharedPtr proposal_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr heartbeat_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_;
  rclcpp::TimerBase::SharedPtr refresh_timer_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
};

int main(int argc, char **argv) {
  double response_timeout = 2.5;
  double max_age = 3.5;
  double heartbeat_timeout = 0.8;
  try {
    for (int i = 1; i < argc; ++i) {
      const std::string argument = argv[i];
      double *target = nullptr;
      if (argument == "--response-timeout") {
        target = &response_timeout;
      } else if (argument == "--max-age") {
        target = &max_age;
      } else if (argument == "--heartbeat-timeout") {
        target = &heartbeat_timeout;
      } else {
        throw std::invalid_argument("unknown argument: " + argument);
      }
      if (++i >= argc) {
        throw std::invalid_argument("missing value for " + argument);
      }
      const std::string value = argv[i];
      size_t used = 0;
      *target = std::stod(value, &used);
      if (used != value.size() || !std::isfinite(*target) || *target <= 0) {
        throw std::invalid_argument("timeouts must be positive finite numbers");
      }
    }
  } catch (const std::exception &error) {
    std::fprintf(stderr, "%s\n", error.what());
    return 2;
  }

  rclcpp::init(0, nullptr, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, signal_handler);
  std::signal(SIGTERM, signal_handler);
  auto node = std::make_shared<Guard>(response_timeout, max_age, heartbeat_timeout);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  while (rclcpp::ok() && !interrupted) {
    executor.spin_once(50ms);
  }
  // Send the zero permit before destroying the publisher or shutting down ROS.
  if (rclcpp::ok()) {
    node->stop("SHUTDOWN");
  }
  executor.remove_node(node);
  node.reset();
  rclcpp::shutdown();
  return 0;
}
