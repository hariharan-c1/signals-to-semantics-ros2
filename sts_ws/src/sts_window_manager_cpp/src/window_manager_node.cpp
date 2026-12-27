// Copyright 2026 Hariharan Chandrasekaran
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sts_interfaces/msg/brake_event.hpp"
#include "sts_interfaces/msg/ego_state.hpp"
#include "sts_interfaces/msg/scenario_window.hpp"
#include "sts_interfaces/srv/finish_input.hpp"
#include "sts_window_manager_cpp/window_manager.hpp"

namespace sts_window_manager_cpp
{
namespace
{
using builtin_interfaces::msg::Time;
using sts_interfaces::msg::BrakeEvent;
using sts_interfaces::msg::EgoState;
using sts_interfaces::msg::ScenarioWindow;
using sts_interfaces::srv::FinishInput;

constexpr int64_t kNsPerSecond = 1000000000;
// finish() can publish every pending window at once, so the topic queue must hold them all.
constexpr size_t kWindowQueue = 16;

int64_t duration_ns(double seconds, const std::string & name)
{
  const auto rounded = std::round(static_cast<long double>(seconds) * kNsPerSecond);
  // 2^63 is the exclusive upper bound. The core checks the sign and the relations.
  if (!std::isfinite(seconds) || seconds < 0 || rounded >= std::ldexp(1.0L, 63)) {
    throw std::invalid_argument(name + " is outside the supported nanosecond duration range");
  }
  return static_cast<int64_t>(rounded);
}

bool well_formed(const Time & stamp)
{
  return stamp.nanosec < kNsPerSecond;
}

int64_t nanoseconds(const Time & stamp)
{
  return static_cast<int64_t>(stamp.sec) * kNsPerSecond + stamp.nanosec;
}

// ROS Time has 32-bit seconds. A context can reach beyond them. The contexts are moved to
// the constant side, because start - pre and end + post could overflow.
bool fits_ros_time(const Trigger & trigger, const WindowConfig & config)
{
  constexpr int64_t first = std::numeric_limits<int32_t>::min() * kNsPerSecond;
  constexpr int64_t past = (int64_t{std::numeric_limits<int32_t>::max()} + 1) * kNsPerSecond;
  return trigger.start_ns >= first + config.pre_context_ns &&
         trigger.end_ns < past - config.post_context_ns;
}

Time source_time(int64_t timestamp_ns)
{
  auto seconds = timestamp_ns / kNsPerSecond;
  auto remainder = timestamp_ns % kNsPerSecond;
  if (remainder < 0) {
    --seconds;
    remainder += kNsPerSecond;
  }
  Time stamp;
  stamp.sec = static_cast<int32_t>(seconds);
  stamp.nanosec = static_cast<uint32_t>(remainder);
  return stamp;
}

EgoState to_message(const EgoSample & sample)
{
  EgoState output;
  output.header.frame_id = "base_link";
  output.header.stamp = source_time(sample.stamp_ns);
  output.longitudinal_velocity_mps = sample.velocity_mps;
  output.longitudinal_acceleration_mps2 = sample.acceleration_mps2.value_or(0.0);
  output.longitudinal_jerk_mps3 = sample.jerk_mps3.value_or(0.0);
  output.velocity_valid = true;
  output.acceleration_valid = sample.acceleration_mps2.has_value();
  output.jerk_valid = sample.jerk_mps3.has_value();
  return output;
}

ScenarioWindow to_message(const Window & window, BrakeEvent && event, int64_t max_gap_ns)
{
  ScenarioWindow output;
  output.header.frame_id = "base_link";
  output.header.stamp = source_time(window.decision_ns);
  output.event = std::move(event);
  output.requested_start_time = source_time(window.requested_start_ns);
  output.requested_end_time = source_time(window.requested_end_ns);
  switch (window.closure) {
    case Closure::Ready:
      output.closure = ScenarioWindow::CLOSURE_READY;
      break;
    case Closure::CapacityLimit:
      output.closure = ScenarioWindow::CLOSURE_CAPACITY_LIMIT;
      break;
    case Closure::EndOfInput:
      output.closure = ScenarioWindow::CLOSURE_END_OF_INPUT;
      break;
  }
  output.complete = window.complete;
  output.start_covered = window.start_covered;
  output.end_covered = window.end_covered;
  output.gap_observed = window.gap_observed;
  output.truncated = window.truncated;
  output.max_input_gap_ns = max_gap_ns;
  output.ego_states.reserve(window.samples.size());
  for (const auto & sample : window.samples) {
    output.ego_states.push_back(to_message(sample));
  }
  return output;
}
}  // namespace

class WindowManagerNode : public rclcpp::Node
{
public:
  WindowManagerNode()
  : Node("window_manager"), config_(declare_config()), manager_(config_)
  {
    publisher_ = create_publisher<ScenarioWindow>(
      "/sts/scenario/window",
      rclcpp::QoS(rclcpp::KeepLast(kWindowQueue)).reliable().transient_local());
    // This node must keep every sample, also when the computer pauses for a moment.
    ego_subscription_ = create_subscription<EgoState>(
      "/sts/ego/state", rclcpp::QoS(rclcpp::KeepLast(100)).reliable().durability_volatile(),
      [this](EgoState::ConstSharedPtr input, const rclcpp::MessageInfo & info) {
        report_loss(info.get_rmw_message_info());
        on_ego_state(*input);
      });
    event_subscription_ = create_subscription<BrakeEvent>(
      "/sts/events/braking", rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile(),
      [this](BrakeEvent::ConstSharedPtr input) {on_event(*input);});
    finish_service_ = create_service<FinishInput>(
      "~/finish",
      [this](FinishInput::Request::ConstSharedPtr request, FinishInput::Response::SharedPtr reply) {
        on_finish(*request, *reply);
      });
  }

  size_t open_windows() const {return manager_.pending();}

private:
  template<typename T>
  T required(const std::string & name, rclcpp::ParameterType type)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = "Required scenario window bound";
    descriptor.read_only = true;
    declare_parameter(name, type, descriptor);
    return get_parameter(name).get_value<T>();
  }

  int64_t required_duration(const std::string & name)
  {
    return duration_ns(required<double>(name, rclcpp::ParameterType::PARAMETER_DOUBLE), name);
  }

  size_t required_count(const std::string & name)
  {
    const auto value = required<int64_t>(name, rclcpp::ParameterType::PARAMETER_INTEGER);
    if (value < 1) {
      throw std::invalid_argument(name + " must be positive");
    }
    return static_cast<size_t>(value);
  }

  WindowConfig declare_config()
  {
    WindowConfig config;
    config.pre_context_ns = required_duration("pre_context_s");
    config.post_context_ns = required_duration("post_context_s");
    config.retention_ns = required_duration("retention_s");
    config.max_gap_ns = required_duration("max_input_gap_s");
    config.max_history = required_count("max_history_samples");
    config.max_window_samples = required_count("max_window_samples");
    config.max_pending = required_count("max_pending_windows");
    if (config.max_pending > kWindowQueue) {
      throw std::invalid_argument("max_pending_windows must be at most the topic queue of 16");
    }
    return config;
  }

  // DDS numbers the messages of one publisher, so a jump shows how many were lost.
  void report_loss(const rmw_message_info_t & info)
  {
    const auto sequence = info.publication_sequence_number;
    if (sequence == RMW_MESSAGE_INFO_SEQUENCE_NUMBER_UNSUPPORTED) {
      return;
    }
    const std::vector<uint8_t> publisher(
      std::begin(info.publisher_gid.data), std::end(info.publisher_gid.data));
    if (publisher == ego_publisher_ && sequence > ego_sequence_ + 1) {
      RCLCPP_WARN_STREAM(
        get_logger(), "Lost " << sequence - ego_sequence_ - 1 << " ego states in transport");
    }
    ego_publisher_ = publisher;
    ego_sequence_ = sequence;
  }

  void on_ego_state(const EgoState & input)
  {
    if (manager_.finished()) {
      RCLCPP_WARN(get_logger(), "Rejected ego state: input is finished");
      return;
    }
    if (input.header.frame_id != "base_link") {
      RCLCPP_WARN(get_logger(), "Rejected ego state: frame must be base_link");
      return;
    }
    if (!well_formed(input.header.stamp)) {
      RCLCPP_WARN(get_logger(), "Rejected ego state: malformed source timestamp");
      return;
    }
    if (!input.velocity_valid) {
      RCLCPP_WARN(get_logger(), "Rejected ego state: velocity is not valid");
      return;
    }
    EgoSample sample;
    sample.stamp_ns = nanoseconds(input.header.stamp);
    sample.velocity_mps = input.longitudinal_velocity_mps;
    if (input.acceleration_valid) {
      sample.acceleration_mps2 = input.longitudinal_acceleration_mps2;
    }
    if (input.jerk_valid) {
      sample.jerk_mps3 = input.longitudinal_jerk_mps3;
    }
    const auto before = manager_.telemetry();
    const auto windows = manager_.add_sample(sample);
    const auto & after = manager_.telemetry();
    if (after.invalid_samples != before.invalid_samples) {
      RCLCPP_WARN(get_logger(), "Rejected ego state: valid value is not finite");
      return;
    }
    if (after.non_increasing_samples != before.non_increasing_samples) {
      RCLCPP_WARN(get_logger(), "Rejected ego state: source timestamp did not increase");
      return;
    }
    last_ego_stamp_ = input.header.stamp;
    publish(windows);
    RCLCPP_DEBUG_STREAM(get_logger(), "Accepted ego state stamp_ns=" << sample.stamp_ns);
  }

  void on_event(const BrakeEvent & input)
  {
    if (manager_.finished()) {
      RCLCPP_WARN(get_logger(), "Rejected braking event: input is finished");
      return;
    }
    if (input.header.frame_id != "base_link") {
      RCLCPP_WARN(get_logger(), "Rejected braking event: frame must be base_link");
      return;
    }
    if (!well_formed(input.header.stamp) || !well_formed(input.start_time) ||
      !well_formed(input.end_time))
    {
      RCLCPP_WARN(get_logger(), "Rejected braking event: malformed source timestamp");
      return;
    }
    const Trigger trigger{
      input.event_id, nanoseconds(input.start_time), nanoseconds(input.end_time),
      nanoseconds(input.header.stamp)};
    if (!fits_ros_time(trigger, config_)) {
      RCLCPP_WARN(get_logger(), "Rejected braking event: requested interval exceeds ROS time");
      return;
    }
    const auto before = manager_.telemetry();
    const auto windows = manager_.add_event(trigger);
    const auto & after = manager_.telemetry();
    if (after.invalid_events != before.invalid_events) {
      RCLCPP_WARN(get_logger(), "Rejected braking event: invalid ID, time order or interval");
      return;
    }
    if (after.stale_events != before.stale_events) {
      RCLCPP_WARN(get_logger(), "Rejected braking event: confirmation time did not increase");
      return;
    }
    if (after.detector_restarts != before.detector_restarts) {
      RCLCPP_WARN(get_logger(), "Braking detector restarted: event IDs start again");
    }
    if (after.skipped_event_ids != before.skipped_event_ids) {
      RCLCPP_WARN_STREAM(
        get_logger(), "Missed " << after.skipped_event_ids - before.skipped_event_ids <<
          " braking events");
    }
    last_event_id_ = input.event_id;
    // Confirmation times are unique among accepted events. IDs repeat after a restart.
    events_.emplace(trigger.confirmed_ns, input);
    publish(windows);
    RCLCPP_DEBUG_STREAM(
      get_logger(), "Accepted braking event stamp_ns=" << trigger.confirmed_ns);
  }

  // The request can overtake queued input, so both sides must agree on what came last.
  void on_finish(const FinishInput::Request & request, FinishInput::Response & reply)
  {
    if (!manager_.finished() && manager_.telemetry().accepted_samples > 0 &&
      request.last_ego_stamp == last_ego_stamp_ && request.last_event_id == last_event_id_)
    {
      publish(manager_.finish());
      RCLCPP_INFO_STREAM(get_logger(), "Input finished after " << last_window_id_ << " windows");
    }
    reply.finished = manager_.finished();
    reply.last_ego_stamp = last_ego_stamp_;
    reply.last_event_id = last_event_id_;
    reply.last_window_id = last_window_id_;
  }

  void publish(const std::vector<Window> & windows)
  {
    for (const auto & window : windows) {
      auto event = events_.extract(window.trigger.confirmed_ns);
      auto output = to_message(window, std::move(event.mapped()), config_.max_gap_ns);
      output.window_id = ++last_window_id_;
      const char * closure = window.closure == Closure::Ready ? "ready" :
        window.closure == Closure::CapacityLimit ? "capacity limit" : "end of input";
      RCLCPP_INFO_STREAM(
        get_logger(), "Window " << output.window_id << " for event " << window.trigger.id << ": " <<
          closure << ", " << (window.complete ? "complete" : "partial") << ", " <<
          window.samples.size() << " samples");
      publisher_->publish(output);
    }
  }

  const WindowConfig config_;
  WindowManager manager_;
  std::map<int64_t, BrakeEvent> events_;
  Time last_ego_stamp_;
  uint64_t last_event_id_ = 0;
  uint64_t last_window_id_ = 0;
  std::vector<uint8_t> ego_publisher_;
  uint64_t ego_sequence_ = 0;
  rclcpp::Publisher<ScenarioWindow>::SharedPtr publisher_;
  rclcpp::Subscription<EgoState>::SharedPtr ego_subscription_;
  rclcpp::Subscription<BrakeEvent>::SharedPtr event_subscription_;
  rclcpp::Service<FinishInput>::SharedPtr finish_service_;
};

}  // namespace sts_window_manager_cpp

int main(int argc, char * argv[])
{
  int exit_code = 0;
  try {
    rclcpp::init(argc, argv);
    const auto node = std::make_shared<sts_window_manager_cpp::WindowManagerNode>();
    rclcpp::spin(node);
    if (node->open_windows() > 0) {
      RCLCPP_WARN_STREAM(
        node->get_logger(), "Stopped without finish: discarded " << node->open_windows() <<
          " open windows");
    }
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("window_manager"), "Window manager failed: %s", error.what());
    exit_code = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return exit_code;
}
