// Copyright 2026 Hariharan Chandrasekaran
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <exception>
#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sts_visualization_cpp/scene_painter.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace sts_visualization_cpp
{

/// The only owner of the transform from odom to base_link.
class OdometryTfNode : public rclcpp::Node
{
public:
  OdometryTfNode()
  : Node("odometry_tf"), broadcaster_(*this)
  {
    rcl_interfaces::msg::ParameterDescriptor fixed;
    fixed.read_only = true;
    prefix_ = declare_parameter<std::string>("frame_prefix", "", fixed);
    subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      "/vehicle/odometry", rclcpp::SensorDataQoS().keep_last(100),
      [this](const nav_msgs::msg::Odometry & input) {publish(input);});
  }

private:
  void publish(const nav_msgs::msg::Odometry & input)
  {
    if (const auto problem = odometry_problem(input)) {
      RCLCPP_WARN_STREAM(get_logger(), "Rejected odometry: " << *problem);
      return;
    }
    geometry_msgs::msg::TransformStamped output;
    // The transform describes the moment of the measurement, not the moment of sending.
    output.header.stamp = input.header.stamp;
    output.header.frame_id = prefix_ + input.header.frame_id;
    output.child_frame_id = prefix_ + input.child_frame_id;
    output.transform.translation.x = input.pose.pose.position.x;
    output.transform.translation.y = input.pose.pose.position.y;
    output.transform.translation.z = input.pose.pose.position.z;
    output.transform.rotation = input.pose.pose.orientation;
    broadcaster_.sendTransform(output);
  }

  std::string prefix_;
  tf2_ros::TransformBroadcaster broadcaster_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_;
};

}  // namespace sts_visualization_cpp

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  int exit_code = 0;
  try {
    rclcpp::spin(std::make_shared<sts_visualization_cpp::OdometryTfNode>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("odometry_tf"), "Odometry TF node failed: %s", error.what());
    exit_code = 1;
  }
  rclcpp::shutdown();
  return exit_code;
}
