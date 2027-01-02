// Copyright 2026 Hariharan Chandrasekaran
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "sts_visualization_cpp/scene_painter.hpp"

namespace
{

using sts_interfaces::msg::ActorState;
using sts_interfaces::msg::ActorStateArray;
using sts_interfaces::msg::BrakeEvent;
using sts_interfaces::msg::EgoState;
using sts_interfaces::msg::ScenarioWindow;
using sts_visualization_cpp::ScenePainter;
using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;

constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
constexpr double kQuarterTurn = 1.5707963267948966;

builtin_interfaces::msg::Time at(int64_t ms)
{
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<int32_t>(ms / 1000);
  stamp.nanosec = static_cast<uint32_t>(ms % 1000 * 1000000);
  return stamp;
}

nav_msgs::msg::Odometry odometry(int64_t ms, double x, double y = 0.0, double yaw = 0.0)
{
  nav_msgs::msg::Odometry message;
  message.header.stamp = at(ms);
  message.header.frame_id = "odom";
  message.child_frame_id = "base_link";
  message.pose.pose.position.x = x;
  message.pose.pose.position.y = y;
  message.pose.pose.orientation.z = std::sin(yaw / 2.0);
  message.pose.pose.orientation.w = std::cos(yaw / 2.0);
  return message;
}

geometry_msgs::msg::TransformStamped transform(const nav_msgs::msg::Odometry & odometry)
{
  geometry_msgs::msg::TransformStamped result;
  result.header = odometry.header;
  result.child_frame_id = odometry.child_frame_id;
  result.transform.translation.x = odometry.pose.pose.position.x;
  result.transform.translation.y = odometry.pose.pose.position.y;
  result.transform.rotation = odometry.pose.pose.orientation;
  return result;
}

ActorState actor(uint32_t id, double x, double y)
{
  ActorState result;
  result.track_id = id;
  result.position.x = x;
  result.position.y = y;
  result.position.z = 0.75;
  result.velocity.x = 12.0;
  result.size.x = 4.5;
  result.size.y = 1.8;
  result.size.z = 1.5;
  result.yaw_valid = result.velocity_valid = result.size_valid = true;
  return result;
}

ActorStateArray list(int64_t ms, const std::vector<ActorState> & actors)
{
  ActorStateArray result;
  result.header.stamp = at(ms);
  result.header.frame_id = "base_link";
  result.actors = actors;
  return result;
}

const Marker * find(const MarkerArray & markers, const std::string & ns, int32_t id = 0)
{
  for (const auto & marker : markers.markers) {
    if (marker.ns == ns && marker.id == id) {
      return &marker;
    }
  }
  return nullptr;
}

bool shown(const MarkerArray & markers, const std::string & ns, int32_t id = 0)
{
  const auto * marker = find(markers, ns, id);
  return marker && marker->action == Marker::ADD;
}

bool removed(const MarkerArray & markers, const std::string & ns, int32_t id = 0)
{
  const auto * marker = find(markers, ns, id);
  return marker && marker->action == Marker::DELETE;
}

bool cleared(const MarkerArray & markers)
{
  return !markers.markers.empty() && markers.markers.front().action == Marker::DELETEALL;
}

class Painter : public ::testing::Test
{
protected:
  ScenePainter painter{{"odom", 3.75, 0.75, 1.8, 1.5, {-1.75, 1.75, 5.25}, 30000000000LL, ""}};
};

TEST(EgoBox, MeasuresFromTheRearAxle)
{
  const auto box = sts_visualization_cpp::ego_box(3.75, 0.75);
  EXPECT_DOUBLE_EQ(box.length_m, 4.5);
  EXPECT_DOUBLE_EQ(box.center_x_m, 1.5);
  EXPECT_DOUBLE_EQ(box.center_x_m + box.length_m / 2.0, 3.75);
  EXPECT_DOUBLE_EQ(box.center_x_m - box.length_m / 2.0, -0.75);
}

TEST(OdometryProblem, NamesEachBrokenRule)
{
  using sts_visualization_cpp::odometry_problem;
  EXPECT_FALSE(odometry_problem(odometry(0, 1.0, 2.0, 0.3)));
  auto message = odometry(0, 0.0);
  message.header.frame_id = "map";
  EXPECT_TRUE(odometry_problem(message));
  message = odometry(0, 0.0);
  message.child_frame_id = "";
  EXPECT_TRUE(odometry_problem(message));
  message = odometry(0, 0.0);
  message.header.stamp.nanosec = 1000000000u;
  EXPECT_TRUE(odometry_problem(message));
  EXPECT_TRUE(odometry_problem(odometry(0, kNan)));
  for (const double w : {0.0, 2.0, kNan}) {
    message = odometry(0, 0.0);
    message.pose.pose.orientation.w = w;
    EXPECT_TRUE(odometry_problem(message)) << w;
  }
}

TEST_F(Painter, DrawsTheEgoBoxOnTheRoad)
{
  const auto straight = painter.add_odometry(odometry(0, 10.0));
  const auto * ego = find(straight, "ego");
  ASSERT_TRUE(ego);
  EXPECT_EQ(ego->header.frame_id, "odom");
  EXPECT_EQ(ego->header.stamp, at(0));
  EXPECT_EQ(ego->type, Marker::CUBE);
  EXPECT_NEAR(ego->pose.position.x, 11.5, 1e-9);
  EXPECT_NEAR(ego->pose.position.z, 0.75, 1e-9);
  EXPECT_DOUBLE_EQ(ego->scale.x, 4.5);
  EXPECT_DOUBLE_EQ(ego->scale.y, 1.8);
  EXPECT_DOUBLE_EQ(ego->scale.z, 1.5);
  EXPECT_GT(ego->color.b, ego->color.r);
  EXPECT_FALSE(shown(straight, "ego_path"));
  for (int32_t i = 0; i < 3; ++i) {
    EXPECT_TRUE(shown(straight, "lanes", i));
  }
  // A car that points to the left reaches to the left of its rear axle.
  const auto turned = painter.add_odometry(odometry(50, 10.0, 5.0, kQuarterTurn));
  EXPECT_NEAR(find(turned, "ego")->pose.position.x, 10.0, 1e-9);
  EXPECT_NEAR(find(turned, "ego")->pose.position.y, 6.5, 1e-9);
  EXPECT_TRUE(shown(turned, "ego_path"));
}

TEST_F(Painter, ShowsATitleOnlyWhenThereIsOne)
{
  EXPECT_FALSE(find(painter.add_odometry(odometry(0, 10.0)), "title"));
  ScenePainter named{{"odom", 3.75, 0.75, 1.8, 1.5, {}, 30000000000LL, "cut_in-1"}};
  const auto drawn = named.add_odometry(odometry(0, 10.0));
  ASSERT_TRUE(shown(drawn, "title"));
  EXPECT_EQ(find(drawn, "title")->text, "cut_in-1");
  EXPECT_LT(find(drawn, "title")->pose.position.x, 10.0);
}

TEST_F(Painter, DrawsLanesAlongTheWholePath)
{
  MarkerArray drawn;
  for (int64_t ms = 0; ms <= 12000; ms += 50) {
    drawn = painter.add_odometry(odometry(ms, 5.0 + ms * 0.0125));
  }
  const auto * path = find(drawn, "ego_path");
  ASSERT_TRUE(path);
  for (int32_t i = 0; i < 3; ++i) {
    const auto * lane = find(drawn, "lanes", i);
    ASSERT_TRUE(lane);
    EXPECT_LT(lane->points.front().x, path->points.front().x);
    EXPECT_GT(lane->points.back().x, path->points.back().x + 100.0);
    EXPECT_DOUBLE_EQ(lane->points.front().y, lane->points.back().y);
  }
}

TEST_F(Painter, PutsActorsOnTheRoad)
{
  const auto ego = odometry(0, 100.0, 20.0, kQuarterTurn);
  const auto drawn = painter.add_actors(list(0, {actor(7, 30.0, 3.5)}), transform(ego));
  const auto * body = find(drawn, "actors", 7);
  ASSERT_TRUE(body);
  // 30 m ahead and 3.5 m to the left of a car that points to the left.
  EXPECT_NEAR(body->pose.position.x, 96.5, 1e-9);
  EXPECT_NEAR(body->pose.position.y, 50.0, 1e-9);
  EXPECT_NEAR(body->pose.position.z, 0.75, 1e-9);
  EXPECT_NEAR(body->pose.orientation.z, std::sin(kQuarterTurn / 2.0), 1e-9);
  EXPECT_EQ(body->type, Marker::CUBE);
  EXPECT_DOUBLE_EQ(body->scale.x, 4.5);
  EXPECT_EQ(body->header.frame_id, "odom");
  const auto * arrow = find(drawn, "actor_speeds", 7);
  ASSERT_TRUE(arrow);
  ASSERT_EQ(arrow->points.size(), 2u);
  EXPECT_NEAR(arrow->points[1].x - arrow->points[0].x, 0.0, 1e-9);
  EXPECT_NEAR(arrow->points[1].y - arrow->points[0].y, 6.0, 1e-9);
  EXPECT_EQ(find(drawn, "actor_labels", 7)->text, "#7");
}

TEST_F(Painter, DoesNotDrawUnknownValuesAsKnown)
{
  const auto road = transform(odometry(0, 0.0));
  EXPECT_TRUE(shown(painter.add_actors(list(0, {actor(1, 20, 0)}), road), "actor_speeds", 1));
  auto unknown = actor(1, 20.0, 0.0);
  unknown.size_valid = false;
  unknown.velocity_valid = false;
  auto drawn = painter.add_actors(list(50, {unknown}), road);
  EXPECT_EQ(find(drawn, "actors", 1)->type, Marker::SPHERE);
  EXPECT_TRUE(removed(drawn, "actor_speeds", 1));
  unknown = actor(1, 20.0, 0.0);
  unknown.yaw_valid = false;
  drawn = painter.add_actors(list(100, {unknown}), road);
  EXPECT_EQ(find(drawn, "actors", 1)->type, Marker::SPHERE);
  unknown = actor(1, 20.0, 0.0);
  unknown.size.y = 0.0;
  unknown.velocity.x = kNan;
  drawn = painter.add_actors(list(150, {unknown}), road);
  EXPECT_EQ(find(drawn, "actors", 1)->type, Marker::SPHERE);
  EXPECT_TRUE(removed(drawn, "actor_speeds", 1));
  drawn = painter.add_actors(list(200, {actor(1, kNan, 0.0)}), road);
  EXPECT_TRUE(removed(drawn, "actors", 1));
}

TEST_F(Painter, RemovesVanishedActors)
{
  const auto road = transform(odometry(0, 0.0));
  painter.add_actors(list(0, {actor(1, 20, 0), actor(2, 30, 0)}), road);
  painter.add_actors(list(50, {actor(1, 20, 0), actor(2, 30, 0)}), road);
  const auto one = painter.add_actors(list(100, {actor(2, 30, 0)}), road);
  for (const auto * ns : {"actors", "actor_labels", "actor_speeds", "actor_paths"}) {
    EXPECT_TRUE(removed(one, ns, 1)) << ns;
    EXPECT_TRUE(shown(one, ns, 2)) << ns;
  }
  const auto none = painter.add_actors(list(150, {}), road);
  EXPECT_TRUE(removed(none, "actors", 2));
  // A returning car starts a new path.
  EXPECT_FALSE(shown(painter.add_actors(list(200, {actor(1, 20, 0)}), road), "actor_paths", 1));
}

BrakeEvent brake(uint64_t id, int64_t start, int64_t end, int64_t confirmed)
{
  BrakeEvent event;
  event.event_id = id;
  event.start_time = at(start);
  event.end_time = at(end);
  event.header.stamp = at(confirmed);
  event.velocity_drop_mps = 4.0;
  event.drop_evidence = BrakeEvent::DROP_AT_OR_ABOVE_THRESHOLD;
  return event;
}

TEST_F(Painter, ShowsABrakeOnlyWhenThePictureHasReachedItsConfirmation)
{
  for (int64_t ms = 0; ms <= 1000; ms += 50) {
    EXPECT_FALSE(shown(painter.add_odometry(odometry(ms, ms / 100.0)), "brakes", 1)) << ms;
  }
  // The event overtakes the odometry of its own confirmation.
  EXPECT_FALSE(shown(painter.add_event(brake(1, 300, 900, 1150)), "brakes", 1));
  EXPECT_FALSE(shown(painter.add_odometry(odometry(1050, 10.5)), "brakes", 1));
  EXPECT_FALSE(shown(painter.add_odometry(odometry(1100, 11.0)), "brakes", 1));
  const auto drawn = painter.add_odometry(odometry(1150, 11.5));
  const auto * line = find(drawn, "brakes", 1);
  ASSERT_TRUE(line);
  ASSERT_EQ(line->points.size(), 13u);
  EXPECT_NEAR(line->points.front().x, 3.0, 1e-9);
  EXPECT_NEAR(line->points.back().x, 9.0, 1e-9);
  EXPECT_GT(line->color.r, 0.9);
  EXPECT_LT(line->color.b, 0.2);
  // The red line must stay clearly above and wider than the path that it covers.
  const auto * path = find(drawn, "ego_path");
  ASSERT_TRUE(path);
  EXPECT_GE(line->points.front().z - path->points.front().z, 0.25);
  EXPECT_GE(line->scale.x, 3.0 * path->scale.x);
  EXPECT_EQ(find(drawn, "brake_labels", 1)->text, "Brake 1: -14 km/h");
  // It stays visible, also for a window that is opened later.
  EXPECT_TRUE(shown(painter.add_odometry(odometry(1200, 12.0)), "brakes", 1));
}

TEST_F(Painter, DescribesWeakAndUnknownBrakes)
{
  for (int64_t ms = 0; ms <= 1000; ms += 50) {
    painter.add_odometry(odometry(ms, ms / 100.0));
  }
  auto weak = brake(1, 300, 600, 900);
  weak.velocity_drop_mps = 0.5;
  weak.drop_evidence = BrakeEvent::DROP_BELOW_THRESHOLD;
  EXPECT_EQ(
    find(painter.add_event(weak), "brake_labels", 1)->text, "Brake 1: weak, -2 km/h");
  auto unknown = brake(2, 300, 600, 950);
  unknown.drop_evidence = BrakeEvent::DROP_UNAVAILABLE;
  EXPECT_EQ(
    find(painter.add_event(unknown), "brake_labels", 2)->text, "Brake 2: speed change unknown");
}

TEST_F(Painter, LabelsAWindowWhenItCloses)
{
  for (int64_t ms = 0; ms <= 1000; ms += 50) {
    painter.add_odometry(odometry(ms, ms / 100.0));
  }
  ScenarioWindow window;
  window.window_id = 3;
  window.header.stamp = at(1050);
  window.event = brake(1, 300, 600, 900);
  window.ego_states.resize(113);
  EXPECT_FALSE(shown(painter.add_window(window), "windows", 3));
  auto drawn = painter.add_odometry(odometry(1050, 10.5));
  ASSERT_TRUE(shown(drawn, "windows", 3));
  EXPECT_EQ(find(drawn, "windows", 3)->text, "Window 3: incomplete\n113 samples");
  window.window_id = 4;
  window.complete = true;
  EXPECT_EQ(
    find(painter.add_window(window), "windows", 4)->text, "Window 4: complete\n113 samples");
}

TEST_F(Painter, ShowsTheSpeedOnlyWhenItIsValid)
{
  painter.add_odometry(odometry(0, 0.0));
  EgoState state;
  state.header.stamp = at(0);
  state.longitudinal_velocity_mps = 15.0;
  state.velocity_valid = true;
  EXPECT_EQ(find(painter.add_ego_state(state), "speed")->text, "54 km/h");
  state.velocity_valid = false;
  EXPECT_TRUE(removed(painter.add_ego_state(state), "speed"));
}

TEST_F(Painter, StartsAgainAfterATimeJump)
{
  const auto road = transform(odometry(0, 0.0));
  for (int64_t ms = 5000; ms <= 6000; ms += 50) {
    painter.add_odometry(odometry(ms, ms / 100.0));
    painter.add_actors(list(ms, {actor(1, 20, 0)}), road);
  }
  ASSERT_TRUE(shown(painter.add_event(brake(1, 5300, 5600, 5900)), "brakes", 1));
  // A pause of one second belongs to the same scene.
  EXPECT_FALSE(cleared(painter.add_odometry(odometry(7000, 70.0))));
  const auto forward = painter.add_odometry(odometry(8001, 0.0));
  EXPECT_TRUE(cleared(forward));
  EXPECT_FALSE(shown(forward, "ego_path"));
  EXPECT_FALSE(shown(forward, "brakes", 1));
  EXPECT_TRUE(shown(forward, "ego"));
  const auto back = painter.add_actors(list(2000, {actor(1, 20, 0)}), road);
  EXPECT_TRUE(cleared(back));
  EXPECT_FALSE(shown(back, "actor_paths", 1));
  EXPECT_FALSE(cleared(painter.add_odometry(odometry(2000, 0.0))));
}

TEST_F(Painter, KeepsPathsLimited)
{
  const auto road = transform(odometry(0, 0.0));
  for (int64_t ms = 0; ms <= 90000; ms += 50) {
    painter.add_odometry(odometry(ms, ms / 100.0));
    painter.add_actors(list(ms, {actor(1, 20, 0)}), road);
  }
  EXPECT_EQ(painter.longest_path(), 601u);
  ScenePainter fast{{"odom", 3.75, 0.75, 1.8, 1.5, {}, 30000000000LL, ""}};
  for (int64_t ms = 0; ms <= 20000; ++ms) {
    fast.add_odometry(odometry(ms, ms / 100.0));
  }
  EXPECT_LE(fast.longest_path(), 4000u);
}

TEST_F(Painter, IgnoresRepeatedAndOldMessages)
{
  const auto road = transform(odometry(0, 0.0));
  painter.add_odometry(odometry(100, 1.0));
  painter.add_actors(list(100, {actor(1, 20, 0)}), road);
  EXPECT_TRUE(painter.add_odometry(odometry(100, 9.0)).markers.empty());
  EXPECT_TRUE(painter.add_odometry(odometry(50, 9.0)).markers.empty());
  EXPECT_TRUE(painter.add_actors(list(100, {}), road).markers.empty());
}

}  // namespace
