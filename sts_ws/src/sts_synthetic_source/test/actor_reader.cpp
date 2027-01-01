// Copyright 2026 Hariharan Chandrasekaran
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <iomanip>
#include <iostream>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sts_interfaces/msg/actor_state_array.hpp"

// Print every field of each actor list, one actor per line, for comparison in Python.
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("actor_reader");
  std::cout << std::setprecision(17);
  auto subscription = node->create_subscription<sts_interfaces::msg::ActorStateArray>(
    "/sts/actors/tracked", rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
    [](const sts_interfaces::msg::ActorStateArray & input) {
      std::cout << "L " << input.header.stamp.sec << ' ' << input.header.stamp.nanosec << ' ' <<
        input.header.frame_id << ' ' << input.actors.size() << std::endl;
      for (const auto & a : input.actors) {
        std::cout << "A " << a.track_id << ' ' << static_cast<int>(a.classification) << ' ' <<
          a.position.x << ' ' << a.position.y << ' ' << a.position.z << ' ' << a.yaw_rad << ' ' <<
          a.velocity.x << ' ' << a.velocity.y << ' ' << a.velocity.z << ' ' <<
          a.size.x << ' ' << a.size.y << ' ' << a.size.z << ' ' <<
          a.yaw_valid << ' ' << a.velocity_valid << ' ' << a.size_valid << std::endl;
      }
    });
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
