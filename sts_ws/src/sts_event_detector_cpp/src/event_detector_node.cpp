// Copyright 2026 Hariharan Chandrasekaran
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <exception>
#include <iterator>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include "builtin_interfaces/msg/time.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sts_event_detector_cpp/braking_detector.hpp"
#include "sts_interfaces/msg/brake_event.hpp"
#include "sts_interfaces/msg/ego_state.hpp"

namespace sts_event_detector_cpp
{
namespace
{
constexpr int64_t kNsPerSecond = 1000000000;

int64_t duration_ns(double seconds, const std::string & name, bool allow_zero = false)
{
  const auto rounded = std::round(static_cast<long double>(seconds) * kNsPerSecond);
  // 2^63 is the exclusive upper bound, exactly representable even when
  // long double has the same precision as double.
  if (!std::isfinite(seconds) || seconds < 0 || rounded >= std::ldexp(1.0L, 63) ||
    (!allow_zero && rounded < 1))
  {
    throw std::invalid_argument(name + " is outside the supported nanosecond duration range");
  }
  return static_cast<int64_t>(rounded);
}

builtin_interfaces::msg::Time source_time(int64_t timestamp_ns)
{
  auto seconds = timestamp_ns / kNsPerSecond;
  auto nanoseconds = timestamp_ns % kNsPerSecond;
  if (nanoseconds < 0) {
    --seconds;
    nanoseconds += kNsPerSecond;
  }
  // All candidate stamps originate from accepted ROS Time components.
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<int32_t>(seconds);
  stamp.nanosec = static_cast<uint32_t>(nanoseconds);
  return stamp;
}

sts_interfaces::msg::BrakeEvent to_message(
  const Candidate & candidate, const DetectorConfig & config, bool closed_on_gap)
{
  using sts_interfaces::msg::BrakeEvent;
  BrakeEvent output;
  output.header.frame_id = "base_link";
  output.header.stamp = source_time(candidate.confirmed_ns);
  output.event_id = candidate.id;
  output.start_time = source_time(candidate.start.stamp_ns);
  output.end_time = source_time(candidate.end.stamp_ns);
  output.start_velocity_mps = candidate.start.velocity_mps;
  output.end_velocity_mps = candidate.end.velocity_mps;
  output.start_ema_velocity_mps = candidate.start.ema_mps;
  output.end_ema_velocity_mps = candidate.end.ema_mps;
  output.min_acceleration_mps2 = candidate.min_acceleration_mps2;
  output.min_jerk_valid = candidate.min_jerk_mps3.has_value();
  output.min_jerk_mps3 = candidate.min_jerk_mps3.value_or(0.0);
  output.pre_median_valid = candidate.pre_median_mps.has_value();
  output.pre_median_velocity_mps = candidate.pre_median_mps.value_or(0.0);
  output.post_median_valid = candidate.post_median_mps.has_value();
  output.post_median_velocity_mps = candidate.post_median_mps.value_or(0.0);
  output.velocity_drop_mps = candidate.drop_mps.value_or(0.0);
  switch (candidate.evidence) {
    case Evidence::Unavailable:
      output.drop_evidence = BrakeEvent::DROP_UNAVAILABLE;
      break;
    case Evidence::Below:
      output.drop_evidence = BrakeEvent::DROP_BELOW_THRESHOLD;
      break;
    case Evidence::AtOrAbove:
      output.drop_evidence = BrakeEvent::DROP_AT_OR_ABOVE_THRESHOLD;
      break;
  }
  output.velocity_evidence_window_ns = config.evidence_window_ns;
  output.velocity_drop_threshold_mps = config.drop_threshold_mps;
  output.closed_on_input_gap = closed_on_gap;
  return output;
}
}  // namespace

class EventDetectorNode : public rclcpp::Node
{
public:
  EventDetectorNode()
  : Node("event_detector"), config_(declare_config()), detector_(config_)
  {
    auto qos = rclcpp::QoS(rclcpp::KeepLast(10));
    qos.reliable().durability_volatile();
    publisher_ = create_publisher<sts_interfaces::msg::BrakeEvent>("/sts/events/braking", qos);
    // Losing samples in a pause can hide a whole brake. Events are rare and keep their depth.
    auto input_qos = rclcpp::QoS(rclcpp::KeepLast(100));
    input_qos.reliable().durability_volatile();
    subscription_ = create_subscription<sts_interfaces::msg::EgoState>(
      "/sts/ego/state", input_qos,
      [this](const sts_interfaces::msg::EgoState::ConstSharedPtr & input,
      const rclcpp::MessageInfo & info) {
        report_loss(info.get_rmw_message_info());
        on_ego_state(*input);
      });
  }

private:
  // Count interior gaps only within one publisher. Unsupported sequences carry no evidence.
  void report_loss(const rmw_message_info_t & info)
  {
    const auto sequence = info.publication_sequence_number;
    if (sequence == RMW_MESSAGE_INFO_SEQUENCE_NUMBER_UNSUPPORTED) {
      return;
    }
    const auto & gid = info.publisher_gid.data;
    if (std::equal(std::begin(gid), std::end(gid), last_writer_.begin()) &&
      last_sequence_ > 0 && sequence > last_sequence_ && sequence - last_sequence_ > 1)
    {
      RCLCPP_WARN_STREAM(
        get_logger(), "Lost " << sequence - last_sequence_ - 1 << " ego states in transport");
    }
    std::copy(std::begin(gid), std::end(gid), last_writer_.begin());
    last_sequence_ = sequence;
  }

  std::array<uint8_t, RMW_GID_STORAGE_SIZE> last_writer_{};
  uint64_t last_sequence_ = 0;

  double required_double(const std::string & name)
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.description = "Required detector development probe";
    descriptor.read_only = true;
    declare_parameter(name, rclcpp::ParameterType::PARAMETER_DOUBLE, descriptor);
    const double value = get_parameter(name).as_double();
    if (!std::isfinite(value)) {
      throw std::invalid_argument(name + " must be finite");
    }
    return value;
  }

  DetectorConfig declare_config()
  {
    const double tau = required_double("ema_tau_s");
    const double acceleration = required_double("a_min_mps2");
    const double jerk = required_double("j_min_mps3");
    const double drop = required_double("min_delta_v_mps");
    const auto hint = duration_ns(required_double("hint_max_age_s"), "hint_max_age_s", true);
    const auto sustain = duration_ns(required_double("entry_sustain_s"), "entry_sustain_s");
    const auto duration = duration_ns(required_double("min_duration_s"), "min_duration_s");
    const double merge = required_double("merge_gap_s");
    const auto gap = duration_ns(required_double("max_input_gap_s"), "max_input_gap_s");
    const double window = required_double("evidence_window_s");
    if (window > merge) {
      throw std::invalid_argument("evidence_window_s must be at most merge_gap_s");
    }
    return {
      tau, acceleration, jerk, drop, hint, sustain, duration, duration_ns(merge, "merge_gap_s"),
      gap, duration_ns(window, "evidence_window_s"), required_double("standstill_tolerance_mps")};
  }

  void on_ego_state(const sts_interfaces::msg::EgoState & input)
  {
    if (input.header.frame_id != "base_link") {
      RCLCPP_WARN(get_logger(), "Rejected ego state: frame must be base_link");
      return;
    }
    if (input.header.stamp.nanosec >= kNsPerSecond) {
      RCLCPP_WARN(get_logger(), "Rejected ego state: malformed source timestamp");
      return;
    }
    const int64_t timestamp_ns =
      static_cast<int64_t>(input.header.stamp.sec) * kNsPerSecond + input.header.stamp.nanosec;
    const auto before = detector_.telemetry();
    const auto velocity = input.velocity_valid ?
      std::optional<double>{input.longitudinal_velocity_mps} : std::nullopt;
    const auto candidate = detector_.update(timestamp_ns, velocity);
    const auto & after = detector_.telemetry();
    if (after.invalid_velocity != before.invalid_velocity) {
      RCLCPP_WARN(get_logger(), "Rejected ego state: invalid forward velocity");
    }
    if (after.non_increasing != before.non_increasing) {
      RCLCPP_WARN(get_logger(), "Rejected ego state: source timestamp did not increase");
    }
    if (after.arithmetic_errors != before.arithmetic_errors) {
      if (after.accepted != before.accepted) {
        RCLCPP_WARN(get_logger(), "Braking evidence unavailable: non-finite velocity drop");
      } else {
        RCLCPP_WARN(get_logger(), "Rejected ego state: non-finite conditioned derivatives");
      }
    }
    const bool gap = after.gaps != before.gaps;
    if (gap) {
      RCLCPP_WARN(get_logger(), "Reset braking detector: source sample gap");
    }
    if (after.discarded_active != before.discarded_active) {
      RCLCPP_WARN(get_logger(), "Discarded active braking candidate on gap");
    }
    if (after.capacity_losses != before.capacity_losses) {
      RCLCPP_WARN(get_logger(), "Braking detector evidence capacity loss");
    }
    if (candidate) {
      publisher_->publish(to_message(*candidate, config_, gap));
    }
    if (after.accepted != before.accepted) {
      RCLCPP_DEBUG_STREAM(get_logger(), "Accepted ego state stamp_ns=" << timestamp_ns);
    }
  }

  const DetectorConfig config_;
  BrakingDetector detector_;
  rclcpp::Publisher<sts_interfaces::msg::BrakeEvent>::SharedPtr publisher_;
  rclcpp::Subscription<sts_interfaces::msg::EgoState>::SharedPtr subscription_;
};

}  // namespace sts_event_detector_cpp

int main(int argc, char * argv[])
{
  int exit_code = 0;
  try {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<sts_event_detector_cpp::EventDetectorNode>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("event_detector"), "Event detector failed: %s", error.what());
    exit_code = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return exit_code;
}
