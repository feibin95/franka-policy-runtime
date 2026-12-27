#include "report.hpp"
#include "sim.hpp"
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
#include <cstdlib>
#include <iostream>
#include <optional>
#include <set>
#include <stdexcept>
#include <thread>
#include <unistd.h>

using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
using Obs = robot_vla_interfaces::msg::Observation;
using Chunk = robot_vla_interfaces::msg::ActionChunk;
using Key = robot_vla_interfaces::msg::ObservationKey;
using vla::Json;

static double monotonic() {
  return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}
static int64_t wall_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}
struct Capture {
  Key key;
  double start, acquired, published;
  std::array<float, 8> state;
};
struct Sample {
  std::array<float, 8> state;
  double sim_time;
  int steps;
};

class Episode : public rclcpp::Node {
public:
  Episode() : Node("v2_episode") {
    observations_ = create_publisher<Obs>("/v2/observation", 10);
    permits_ = create_subscription<std_msgs::msg::Int64>(
        "/v2/permit", 10,
        [this](std_msgs::msg::Int64::ConstSharedPtr msg,
               const rclcpp::MessageInfo &info) {
          on_permit(msg->data, info.get_rmw_message_info().source_timestamp);
        });
    heartbeats_ = create_subscription<std_msgs::msg::Empty>(
        "/v2/heartbeat", 10,
        [this](std_msgs::msg::Empty::ConstSharedPtr,
               const rclcpp::MessageInfo &info) {
          heartbeat_source_ =
              std::max(heartbeat_source_,
                       int64_t(info.get_rmw_message_info().source_timestamp));
        });
    command_sub_ = create_subscription<Chunk>(
        "/v2/command", 10, [this](Chunk::ConstSharedPtr msg) {
          commands_.emplace_back(monotonic(), msg);
        });
    proposed_sub_ = create_subscription<Chunk>(
        "/v2/proposed", 10, [this](Chunk::ConstSharedPtr msg) {
          proposals_.emplace_back(monotonic(), msg->source);
        });
    resets_ = create_client<std_srvs::srv::Trigger>("/v2/reset");
    executor_.add_node(get_node_base_interface());
  }

  void run(const std::string &mode) {
    wait(
        [&] {
          return observations_->get_subscription_count() >= 2 &&
                 command_sub_->get_publisher_count() &&
                 proposed_sub_->get_publisher_count() &&
                 resets_->service_is_ready() &&
                 heartbeat_source_ > wall_ns() - 800000000 && last_permit_ts_;
        },
        90, "peers and model warm-up");
    reset();
    if (mode == "timeout")
      timeout_fault();
    if (mode == "policy" || mode == "guard")
      mid_chunk_fault(mode);
    while (!success_ && sim_.steps() < 300) {
      Capture observation = observe();
      if (fault_event_after_reset_) {
        fault_event_after_reset_->set("new_observation_generation",
                                      int64_t(observation.key.generation));
        fault_event_after_reset_.reset();
      }
      execute(observation, command_for(observation), "");
    }
    if (!success_)
      throw std::runtime_error("task did not succeed in 300 steps");
    if (steps_ != sim_.steps())
      throw std::runtime_error("executed and simulator step counts differ");
  }

  void report(const std::string &path, const std::string &error) {
    auto output = Json::object();
    output.set("success", error.empty() && success_);
    output.set("executed_steps", steps_);
    output.set("simulator_steps", sim_.steps());
    output.set("final_sim_time", sim_.sim_time());
    output.set("rollout_elapsed_s",
               rollout_start_ ? last_step_ - rollout_start_ : 0.);
    output.set("events", events_);
    output.set("rounds", rounds_);
    if (!error.empty())
      output.set("error", error);
    output.save(path);
  }

private:
  void pump() { executor_.spin_some(5ms); }
  template <class Predicate>
  void wait(Predicate predicate, double seconds, const char *what) {
    const auto end = monotonic() + seconds;
    while (rclcpp::ok() && monotonic() < end) {
      pump();
      if (predicate())
        return;
      std::this_thread::sleep_for(5ms);
    }
    throw std::runtime_error(std::string("timeout waiting for ") + what);
  }
  void expire() {
    if (permit_ && monotonic() >= until_) {
      revoked_.insert(permit_);
      permit_ = 0;
    }
  }
  void on_permit(int64_t value, int64_t timestamp) {
    expire();
    double age = (wall_ns() - timestamp) / 1e9;
    if (timestamp <= last_permit_ts_ || age < 0 || age >= 0.8)
      return;
    last_permit_ts_ = timestamp;
    last_permit_value_ = value;
    if (value <= 0) {
      if (permit_)
        revoked_.insert(permit_);
      if (generation_)
        revoked_.insert(generation_);
      permit_ = 0;
    } else if (value >= generation_ && value >= permit_ &&
               !revoked_.count(value)) {
      permit_ = value;
      until_ = monotonic() + 0.8 - age;
    }
  }
  bool allowed() {
    expire();
    return generation_ > 0 && permit_ == generation_ &&
           !revoked_.count(generation_);
  }
  void reset() {
    wait([&] { return resets_->service_is_ready(); }, 20, "reset service");
    auto future = resets_->async_send_request(
        std::make_shared<std_srvs::srv::Trigger::Request>());
    wait([&] { return future.wait_for(0s) == std::future_status::ready; }, 10,
         "reset response");
    auto reply = future.get();
    if (!reply->success)
      throw std::runtime_error("reset rejected: " + reply->message);
    wait(
        [&] {
          expire();
          return permit_ > generation_ && !revoked_.count(permit_);
        },
        10, "new permit");
    generation_ = permit_;
    auto event = Json::object();
    event.set("event", "reset");
    event.set("generation", generation_);
    events_.append(event);
  }
  Capture observe() {
    Capture captured;
    captured.start = monotonic();
    auto stamp = wall_ns();
    auto data = sim_.observe();
    captured.acquired = monotonic();
    captured.state = data.state;
    Obs msg;
    msg.source.generation = generation_;
    msg.source.observation_id = ++observation_id_;
    msg.source.captured_at.sec = int32_t(stamp / 1000000000);
    msg.source.captured_at.nanosec = uint32_t(stamp % 1000000000);
    captured.key = msg.source;
    msg.robot_state = data.state;
    msg.task = data.task;
    auto image = [&](sensor_msgs::msg::Image &image,
                     std::vector<uint8_t> &pixels) {
      image.header.stamp = msg.source.captured_at;
      image.height = 256;
      image.width = 256;
      image.encoding = "rgb8";
      image.step = 768;
      image.data = std::move(pixels);
    };
    image(msg.scene_camera, data.scene);
    image(msg.wrist_camera, data.wrist);
    pump();
    if (!allowed())
      throw std::runtime_error("permit unavailable before observation");
    observations_->publish(msg);
    captured.published = monotonic();
    return captured;
  }
  using Command = std::pair<double, Chunk::ConstSharedPtr>;
  Command command_for(const Capture &obs) {
    Command found;
    wait(
        [&] {
          for (const auto &command : commands_) {
            const auto &src = command.second->source;
            if (src.generation == obs.key.generation &&
                src.observation_id == obs.key.observation_id) {
              found = command;
              return true;
            }
          }
          return false;
        },
        8, "command");
    const auto &chunk = *found.second;
    if (chunk.source != obs.key || chunk.actions.empty() ||
        chunk.actions.size() > 10 || found.first - obs.start >= 3.5)
      throw std::runtime_error("invalid or stale action chunk");
    for (const auto &action : chunk.actions)
      for (float value : action.values)
        if (!std::isfinite(value))
          throw std::runtime_error("nonfinite action");
    return found;
  }
  void kill_test_target(const std::string &role) {
    const char *raw = std::getenv(role == "guard" ? "VLA_TEST_GUARD_PID"
                                                  : "VLA_TEST_POLICY_PID");
    if (!raw)
      throw std::runtime_error("missing fault-injection PID");
    char *end = nullptr;
    long pid = std::strtol(raw, &end, 10);
    if (*end || pid <= 1 || pid == getpid() || pid != static_cast<pid_t>(pid))
      throw std::runtime_error("invalid fault-injection PID");
    killed_ns_ = wall_ns();
    killed_at_ = monotonic();
    if (::kill(static_cast<pid_t>(pid), SIGKILL) != 0)
      throw std::runtime_error("fault injection failed");
  }
  int execute(const Capture &obs, const Command &command,
              const std::string &inject) {
    if (!rollout_start_)
      rollout_start_ = obs.acquired;
    if (previous_round_)
      previous_round_->set("to_next_observation_acquired_s",
                           obs.acquired - previous_acquired_);
    auto round = Json::object();
    round.set("generation", int64_t(obs.key.generation));
    round.set("observation_id", int64_t(obs.key.observation_id));
    round.set("acquired_to_command_s", command.first - obs.acquired);
    round.set("observation_to_command_s", command.first - obs.published);
    round.set_null("to_next_observation_acquired_s");
    auto samples = Json::array();
    auto chunk_start = monotonic();
    int applied = 0;
    for (const auto &action : command.second->actions) {
      if (!inject.empty()) {
        if (applied == 2)
          kill_test_target(inject);
        if (applied >= 2)
          std::this_thread::sleep_for(200ms);
      }
      pump();
      if (!allowed()) {
        if (inject.empty())
          throw std::runtime_error("permit lost during action chunk");
        break;
      }
      if (monotonic() - obs.start >= 3.5)
        throw std::runtime_error("observation expired");
      const auto before = monotonic();
      success_ = sim_.step(action.values);
      last_step_ = monotonic();
      samples.append(last_step_ - before);
      ++applied;
      ++steps_;
      if (steps_ != sim_.steps())
        throw std::runtime_error("simulator step mismatch");
      if (success_ || steps_ >= 300)
        break;
    }
    round.set("step_s", samples);
    round.set("chunk_execution_wall_s", monotonic() - chunk_start);
    rounds_.append(round);
    previous_round_ = round;
    previous_acquired_ = obs.acquired;
    return applied;
  }
  Sample sample() {
    return {sim_.observe().state, sim_.sim_time(), sim_.steps()};
  }
  void stationary(Json &event, const Sample &before) {
    const auto after = sample();
    bool held = before.state == after.state && before.steps == after.steps &&
                before.sim_time == after.sim_time;
    event.set("state_before", Json::numbers(before.state));
    event.set("state_after", Json::numbers(after.state));
    event.set("sim_steps_before", before.steps);
    event.set("sim_steps_after", after.steps);
    event.set("sim_time_before", before.sim_time);
    event.set("sim_time_after", after.sim_time);
    event.set("stationary", held);
    if (!held)
      throw std::runtime_error("simulator moved after the stop");
  }
  void timeout_fault() {
    const auto old = observe();
    wait([&] { return revoked_.count(old.key.generation); }, 8,
         "response timeout");
    auto before = sample();
    reset();
    double reset_at = monotonic();
    wait(
        [&] {
          return std::any_of(
              proposals_.begin(), proposals_.end(), [&](const auto &p) {
                return p.first >= reset_at && p.second == old.key;
              });
        },
        10, "late proposal after reset");
    auto quiet_until = monotonic() + 0.6;
    wait([&] { return monotonic() >= quiet_until; }, 2,
         "late-command observation window");
    auto event = Json::object();
    event.set("event", "fault_check");
    event.set("old_generation", int64_t(old.key.generation));
    event.set("reset_generation", generation_);
    auto count =
        std::count_if(commands_.begin(), commands_.end(), [&](const auto &cmd) {
          return cmd.second->source == old.key;
        });
    event.set("old_commands", int(count));
    stationary(event, before);
    events_.append(event);
    if (count || before.steps)
      throw std::runtime_error("timed-out action executed");
  }
  void mid_chunk_fault(const std::string &role) {
    auto obs = observe();
    auto command = command_for(obs);
    int planned = int(command.second->actions.size());
    if (planned != 10)
      throw std::runtime_error("expected ten actions for fault injection");
    int applied = execute(obs, command, role);
    auto blocked_at = monotonic();
    auto stopped = sample();
    if (!killed_ns_ || allowed() || applied < 2 || applied >= planned ||
        obs.state == stopped.state)
      throw std::runtime_error(
          "expected motion followed by an interrupted chunk");
    auto event = Json::object();
    event.set("event", "mid_chunk_loss");
    event.set("target", role);
    event.set("generation", generation_);
    event.set("planned", planned);
    event.set("observed_steps", applied);
    event.set("dropped", planned - applied);
    event.set("detection_s", blocked_at - killed_at_);
    wait([&] { return monotonic() >= blocked_at + 0.45; }, 2,
         "stationary samples");
    stationary(event, stopped);
    wait(
        [&] {
          return role == "policy"
                     ? heartbeat_source_ > killed_ns_
                     : last_permit_ts_ > killed_ns_ && last_permit_value_ == 0;
        },
        85, "replacement process");
    if (allowed() || permit_)
      throw std::runtime_error("old generation revived after restart");
    reset();
    event.set("reset_generation", generation_);
    events_.append(event);
    fault_event_after_reset_ = event;
  }

  rclcpp::executors::SingleThreadedExecutor executor_;
  vla::Sim sim_;
  int steps_ = 0;
  bool success_ = false;
  int64_t generation_ = 0, permit_ = 0, last_permit_ts_ = 0,
          last_permit_value_ = 0;
  int64_t heartbeat_source_ = 0, killed_ns_ = 0;
  uint64_t observation_id_ = 0;
  double until_ = 0, rollout_start_ = 0, last_step_ = 0, previous_acquired_ = 0,
         killed_at_ = 0;
  std::set<int64_t> revoked_;
  std::vector<Command> commands_;
  std::vector<std::pair<double, Key>> proposals_;
  Json rounds_ = Json::array(), events_ = Json::array();
  std::optional<Json> previous_round_, fault_event_after_reset_;
  rclcpp::Publisher<Obs>::SharedPtr observations_;
  rclcpp::Subscription<std_msgs::msg::Int64>::SharedPtr permits_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr heartbeats_;
  rclcpp::Subscription<Chunk>::SharedPtr command_sub_, proposed_sub_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr resets_;
};

int main(int argc, char **argv) {
  try {
    std::string path, mode;
    for (int i = 1; i < argc; ++i) {
      std::string arg = argv[i];
      if (arg == "--report" && i + 1 < argc)
        path = argv[++i];
      else if (arg == "--test-timeout" && mode.empty())
        mode = "timeout";
      else if (arg == "--mid-chunk-loss" && mode.empty() && i + 1 < argc) {
        mode = argv[++i];
        if (mode != "guard" && mode != "policy")
          throw std::invalid_argument("invalid fault target");
      } else
        throw std::invalid_argument("invalid episode arguments");
    }
    if (path.empty())
      throw std::invalid_argument("--report is required");
    rclcpp::init(0, nullptr);
    auto node = std::make_shared<Episode>();
    std::string error;
    try {
      node->run(mode);
    } catch (const std::exception &e) {
      error = e.what();
    }
    node->report(path, error);
    rclcpp::shutdown();
    if (!error.empty())
      throw std::runtime_error(error);
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
