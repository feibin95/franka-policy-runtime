#include "policy.hpp"

#include <rclcpp/rclcpp.hpp>
#include <robot_vla_interfaces/msg/action_chunk.hpp>
#include <robot_vla_interfaces/msg/observation.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/int64.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <iostream>
#include <mutex>
#include <set>
#include <thread>
#include <tuple>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Observation = robot_vla_interfaces::msg::Observation;
using Chunk = robot_vla_interfaces::msg::ActionChunk;
using Key = std::tuple<uint64_t, uint64_t, int32_t, uint32_t>;

class PolicyNode : public rclcpp::Node {
public:
  explicit PolicyNode(double delay) : Node("v2_policy"), first_delay_(delay) {
    proposals_ = create_publisher<Chunk>("/v2/proposed", 10);
    heartbeat_ = create_publisher<std_msgs::msg::Empty>("/v2/heartbeat", 10);
    observations_ = create_subscription<Observation>(
        "/v2/observation", 10, [this](Observation::ConstSharedPtr observation) {
          on_observation(observation);
        });
    permits_ = create_subscription<std_msgs::msg::Int64>(
        "/v2/permit", 10, [this](std_msgs::msg::Int64::ConstSharedPtr msg) {
          on_permit(msg->data);
        });
    timer_ = create_wall_timer(200ms, [this] {
      if (ready_)
        heartbeat_->publish(std_msgs::msg::Empty());
    });
    worker_ = std::thread([this] { run_inference(); });
  }

  ~PolicyNode() override {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_ = true;
    }
    condition_.notify_one();
    worker_.join();
  }

  bool failed() const { return failed_; }

private:
  void enqueue(const Observation::ConstSharedPtr &message) {
    const auto &source = message->source;
    Key key{source.generation, source.observation_id, source.captured_at.sec,
            source.captured_at.nanosec};
    if (seen_.insert(key).second) {
      jobs_.push_back(message);
      condition_.notify_one();
    }
  }

  void on_observation(const Observation::ConstSharedPtr &message) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (permit_ && message->source.generation == permit_) {
      enqueue(message);
    } else if (message->source.generation > permit_) {
      // Separate ROS topics can deliver the observation before its permit.
      waiting_.emplace_back(Clock::now(), message);
      if (waiting_.size() > 32)
        waiting_.pop_front();
    }
  }

  void on_permit(int64_t value) {
    std::lock_guard<std::mutex> lock(mutex_);
    uint64_t generation = value > 0 ? static_cast<uint64_t>(value) : 0;
    if (generation != permit_)
      seen_.clear();
    permit_ = generation;
    for (auto it = waiting_.begin(); it != waiting_.end();) {
      auto source = it->second->source.generation;
      if (Clock::now() - it->first > 3500ms || source < permit_) {
        it = waiting_.erase(it);
      } else if (source == permit_) {
        enqueue(it->second);
        it = waiting_.erase(it);
      } else {
        ++it;
      }
    }
  }

  void run_inference() {
    try {
      vla::Policy model;
      ready_ = true;
      RCLCPP_INFO(get_logger(), "POLICY_WORKER_READY");
      bool first = true;
      while (rclcpp::ok()) {
        Observation::ConstSharedPtr message;
        {
          std::unique_lock<std::mutex> lock(mutex_);
          condition_.wait(lock, [this] { return stopping_ || !jobs_.empty(); });
          if (stopping_)
            break;
          message = jobs_.front();
          jobs_.pop_front();
          if (message->source.generation != permit_)
            continue;
          if (first && condition_.wait_for(lock, first_delay_,
                                           [this] { return stopping_; }))
            break;
          first = false;
        }
        const auto start = Clock::now();
        const auto actions = model.predict(message->scene_camera.data,
                                           message->wrist_camera.data,
                                           message->robot_state, message->task);
        const double elapsed =
            std::chrono::duration<double>(Clock::now() - start).count();
        Chunk chunk;
        chunk.source = message->source;
        for (const auto &action : actions) {
          robot_vla_interfaces::msg::Action7 item;
          item.values = action;
          chunk.actions.push_back(item);
        }
        if (!rclcpp::ok())
          break;
        // Publish even if this generation was revoked during inference. The
        // Guard independently rejects a late in-flight result, including after
        // a reset.
        proposals_->publish(chunk);
        RCLCPP_INFO(
            get_logger(),
            "POLICY_RESULT generation=%llu id=%llu inference_s=%.6f",
            static_cast<unsigned long long>(chunk.source.generation),
            static_cast<unsigned long long>(chunk.source.observation_id),
            elapsed);
      }
    } catch (const std::exception &error) {
      failed_ = true;
      RCLCPP_ERROR(get_logger(), "POLICY_WORKER_ERROR %s", error.what());
      if (rclcpp::ok())
        rclcpp::shutdown();
    }
    ready_ = false;
  }

  std::chrono::duration<double> first_delay_;
  std::atomic<bool> ready_{false}, failed_{false};
  std::mutex mutex_;
  std::condition_variable condition_;
  bool stopping_ = false;
  uint64_t permit_ = 0;
  std::deque<Observation::ConstSharedPtr> jobs_;
  std::deque<std::pair<Clock::time_point, Observation::ConstSharedPtr>>
      waiting_;
  std::set<Key> seen_;
  rclcpp::Publisher<Chunk>::SharedPtr proposals_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr heartbeat_;
  rclcpp::Subscription<Observation>::SharedPtr observations_;
  rclcpp::Subscription<std_msgs::msg::Int64>::SharedPtr permits_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::thread worker_;
};

int main(int argc, char **argv) {
  try {
    double delay = 0;
    if (argc == 3 && std::string(argv[1]) == "--delay-first")
      delay = std::stod(argv[2]);
    else if (argc != 1)
      throw std::invalid_argument(
          "usage: vla_native_policy [--delay-first seconds]");
    if (!std::isfinite(delay) || delay < 0)
      throw std::invalid_argument("invalid delay");
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PolicyNode>(delay);
    rclcpp::spin(node);
    bool failed = node->failed();
    node.reset();
    if (rclcpp::ok())
      rclcpp::shutdown();
    return failed ? 1 : 0;
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
