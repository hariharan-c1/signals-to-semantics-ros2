// Copyright 2026 Hariharan Chandrasekaran
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <iterator>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "nav_msgs/msg/odometry.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sts_interfaces/msg/actor_state_array.hpp"
#include "sts_interfaces/msg/brake_event.hpp"
#include "sts_interfaces/msg/ego_state.hpp"
#include "sts_interfaces/msg/scenario_window.hpp"
#include "sts_visualization_cpp/scene_painter.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/create_timer_ros.h"
#include "tf2_ros/message_filter.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

namespace sts_visualization_cpp
{

using sts_interfaces::msg::ActorStateArray;
using sts_interfaces::msg::BrakeEvent;
using sts_interfaces::msg::EgoState;
using sts_interfaces::msg::ScenarioWindow;
using visualization_msgs::msg::MarkerArray;

class SceneMarkersNode : public rclcpp::Node
{
public:
  SceneMarkersNode()
  : Node("scene_markers"), prefix_(read_prefix()), painter_(read_config()), buffer_(get_clock())
  {
    // All callbacks share one thread, so the painter needs no lock.
    buffer_.setCreateTimerInterface(
      std::make_shared<tf2_ros::CreateTimerROS>(
        get_node_base_interface(), get_node_timers_interface()));
    listener_ = std::make_unique<tf2_ros::TransformListener>(buffer_, this, false);
    // Hold each actor list until the transform of its own moment is known.
    filter_ = std::make_unique<Filter>(
      buffer_, prefix_ + "odom", 100, get_node_logging_interface(), get_node_clock_interface(),
      kLongestWait);
    filter_->registerCallback(&SceneMarkersNode::on_actors, this);
    // The filter drops late lists silently, so this node counts them.
    overdue_ = create_wall_timer(std::chrono::milliseconds(250), [this]() {report_overdue();});

    publisher_ = create_publisher<MarkerArray>("/sts/visualization/markers", reliable(10));
    odometry_ = create_subscription<nav_msgs::msg::Odometry>(
      "/vehicle/odometry", rclcpp::SensorDataQoS().keep_last(100),
      [this](const nav_msgs::msg::Odometry & input) {
        if (const auto problem = odometry_problem(input)) {
          RCLCPP_WARN_STREAM(get_logger(), "Rejected odometry: " << *problem);
          return;
        }
        publish(painter_.add_odometry(input));
      });
    actors_ = create_subscription<ActorStateArray>(
      "/sts/actors/tracked", reliable(100),
      [this](const ActorStateArray & input) {
        if (!in_base_link(input)) {
          return;
        }
        auto named = std::make_shared<ActorStateArray>(input);
        named->header.frame_id = prefix_ + named->header.frame_id;
        waiting_.emplace(stamp_ns(*named), std::chrono::steady_clock::now());
        filter_->add(named);
      });
    states_ = create_subscription<EgoState>(
      "/sts/ego/state", reliable(100), [this](const EgoState & input) {
        if (in_base_link(input)) {
          publish(painter_.add_ego_state(input));
        }
      });
    events_ = create_subscription<BrakeEvent>(
      "/sts/events/braking", reliable(10), [this](const BrakeEvent & input) {
        if (in_base_link(input)) {
          publish(painter_.add_event(input));
        }
      });
    windows_ = create_subscription<ScenarioWindow>(
      "/sts/scenario/window", reliable(16), [this](const ScenarioWindow & input) {
        if (in_base_link(input)) {
          publish(painter_.add_window(input));
        }
      });
  }

private:
  using Filter = tf2_ros::MessageFilter<ActorStateArray>;
  static constexpr std::chrono::milliseconds kLongestWait{1000};

  static rclcpp::QoS reliable(size_t depth)
  {
    return rclcpp::QoS(rclcpp::KeepLast(depth)).reliable().durability_volatile();
  }

  static rcl_interfaces::msg::ParameterDescriptor fixed()
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    return descriptor;
  }

  std::string read_prefix()
  {
    return declare_parameter<std::string>("frame_prefix", "", fixed());
  }

  double required(const std::string & name)
  {
    const auto value = declare_parameter<double>(name, fixed());
    if (!std::isfinite(value) || value <= 0.0) {
      throw std::invalid_argument(name + " must be finite and positive");
    }
    return value;
  }

  PainterConfig read_config()
  {
    PainterConfig config;
    config.frame = prefix_ + "odom";
    config.ego_front_m = required("ego_front_m");
    config.ego_rear_m = required("ego_rear_m");
    config.ego_width_m = required("ego_width_m");
    config.ego_height_m = required("ego_height_m");
    config.path_ns = static_cast<int64_t>(required("path_s") * 1e9);
    config.title = declare_parameter<std::string>("title", "", fixed());
    config.lane_lines_m = declare_parameter<std::vector<double>>("lane_lines_m", fixed());
    return config;
  }

  template<typename Message>
  bool in_base_link(const Message & input)
  {
    if (input.header.frame_id == "base_link" && input.header.stamp.nanosec < 1000000000u) {
      return true;
    }
    RCLCPP_WARN(get_logger(), "Rejected message: frame must be base_link with a valid stamp");
    return false;
  }

  static int64_t stamp_ns(const ActorStateArray & input)
  {
    return input.header.stamp.sec * 1000000000LL + input.header.stamp.nanosec;
  }

  void report_overdue()
  {
    // Leave the filter a little longer than its own limit.
    const auto limit = std::chrono::steady_clock::now() - kLongestWait - kLongestWait / 4;
    size_t dropped = 0;
    for (auto item = waiting_.begin(); item != waiting_.end(); ) {
      const bool late = item->second < limit;
      dropped += late;
      item = late ? waiting_.erase(item) : std::next(item);
    }
    if (dropped > 0) {
      RCLCPP_WARN_STREAM(
        get_logger(), "Dropped " << dropped << " actor lists without a transform of their moment");
    }
  }

  void on_actors(const ActorStateArray::ConstSharedPtr & input)
  {
    waiting_.erase(stamp_ns(*input));
    try {
      publish(
        painter_.add_actors(
          *input, buffer_.lookupTransform(
            prefix_ + "odom", input->header.frame_id, tf2_ros::fromMsg(input->header.stamp))));
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_STREAM(get_logger(), "Dropped actor list: " << error.what());
    }
  }

  void publish(const MarkerArray & markers)
  {
    if (!markers.markers.empty()) {
      publisher_->publish(markers);
    }
  }

  std::string prefix_;
  ScenePainter painter_;
  tf2_ros::Buffer buffer_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  std::unique_ptr<Filter> filter_;
  std::map<int64_t, std::chrono::steady_clock::time_point> waiting_;
  rclcpp::TimerBase::SharedPtr overdue_;
  rclcpp::Publisher<MarkerArray>::SharedPtr publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_;
  rclcpp::Subscription<ActorStateArray>::SharedPtr actors_;
  rclcpp::Subscription<EgoState>::SharedPtr states_;
  rclcpp::Subscription<BrakeEvent>::SharedPtr events_;
  rclcpp::Subscription<ScenarioWindow>::SharedPtr windows_;
};

}  // namespace sts_visualization_cpp

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    rclcpp::spin(std::make_shared<sts_visualization_cpp::SceneMarkersNode>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("scene_markers"), "Scene markers failed: %s", error.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
