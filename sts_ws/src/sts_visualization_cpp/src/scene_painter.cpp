// Copyright 2026 Hariharan Chandrasekaran
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include "sts_visualization_cpp/scene_painter.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <utility>

#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace sts_visualization_cpp
{

namespace
{

using geometry_msgs::msg::Point;
using geometry_msgs::msg::Pose;

constexpr int64_t kSecond = 1000000000LL;
constexpr int64_t kJump = kSecond;
constexpr size_t kMaxPath = 4000;
constexpr size_t kMaxWaiting = 16;
constexpr size_t kMaxLasting = 48;
constexpr double kUnknownSize = 1.0;
constexpr double kArrowSeconds = 0.5;
constexpr double kSlowest = 0.1;
constexpr double kLaneBehind = 30.0;
constexpr double kLaneAhead = 150.0;
constexpr double kBesideRoad = -12.5;
// Far apart in height, because RViz2 mixes lines that lie close together far away.
constexpr double kLaneHeight = 0.01;
constexpr double kPathHeight = 0.1;
constexpr double kBrakeHeight = 0.4;
constexpr double kBesideTextSize = 1.6;

int64_t to_ns(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<int64_t>(stamp.sec) * kSecond + stamp.nanosec;
}

Point point(double x, double y, double z)
{
  Point result;
  result.x = x;
  result.y = y;
  result.z = z;
  return result;
}

Point shifted(const Pose & pose, double x, double y, double z)
{
  const tf2::Quaternion rotation(
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w);
  const auto offset = tf2::quatRotate(rotation, tf2::Vector3(x, y, z));
  return point(
    pose.position.x + offset.x(), pose.position.y + offset.y(), pose.position.z + offset.z());
}

template<typename ... Values>
std::string format(const char * pattern, Values... values)
{
  char buffer[96];
  std::snprintf(buffer, sizeof(buffer), pattern, values ...);
  return buffer;
}

bool finite(double a, double b, double c)
{
  return std::isfinite(a) && std::isfinite(b) && std::isfinite(c);
}

std::string describe(const sts_interfaces::msg::BrakeEvent & event)
{
  using sts_interfaces::msg::BrakeEvent;
  const auto id = static_cast<unsigned long long>(event.event_id);  // NOLINT(runtime/int)
  const double kmh = -3.6 * event.velocity_drop_mps;
  switch (event.drop_evidence) {
    case BrakeEvent::DROP_AT_OR_ABOVE_THRESHOLD:
      return format("Brake %llu: %.0f km/h", id, kmh);
    case BrakeEvent::DROP_BELOW_THRESHOLD:
      return format("Brake %llu: weak, %.0f km/h", id, kmh);
    default:
      return format("Brake %llu: speed change unknown", id);
  }
}

}  // namespace

std::optional<std::string> odometry_problem(const nav_msgs::msg::Odometry & odometry)
{
  if (odometry.header.frame_id != "odom") {
    return "frame_id must be odom";
  }
  if (odometry.child_frame_id != "base_link") {
    return "child_frame_id must be base_link";
  }
  if (odometry.header.stamp.nanosec >= kSecond) {
    return "malformed source timestamp";
  }
  const auto & position = odometry.pose.pose.position;
  const auto & q = odometry.pose.pose.orientation;
  if (!finite(position.x, position.y, position.z)) {
    return "position is not finite";
  }
  const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  // This also catches values that are not finite.
  if (!(std::abs(norm - 1.0) < 1e-3)) {
    return "rotation is not normalized";
  }
  return std::nullopt;
}

EgoBox ego_box(double front_m, double rear_m)
{
  // The rear axle is not the middle of the car.
  return {(front_m - rear_m) / 2.0, front_m + rear_m};
}

ScenePainter::ScenePainter(PainterConfig config)
: config_(std::move(config))
{
}

ScenePainter::Marker ScenePainter::marker(
  const std::string & ns, int32_t id, int32_t type, int64_t stamp_ns, float r, float g,
  float b) const
{
  Marker result;
  result.header.frame_id = config_.frame;
  result.header.stamp.sec = static_cast<int32_t>(stamp_ns / kSecond);
  result.header.stamp.nanosec = static_cast<uint32_t>(stamp_ns % kSecond);
  result.ns = ns;
  result.id = id;
  result.type = type;
  result.action = Marker::ADD;
  result.pose.orientation.w = 1.0;
  result.color.r = r;
  result.color.g = g;
  result.color.b = b;
  result.color.a = 1.0;
  return result;
}

ScenePainter::Marker ScenePainter::text(
  const std::string & ns, int32_t id, int64_t stamp_ns, const std::string & content,
  const Point & position) const
{
  auto result = marker(ns, id, Marker::TEXT_VIEW_FACING, stamp_ns, 1.0, 1.0, 1.0);
  result.pose.position = position;
  result.scale.z = 1.1;
  result.text = content;
  return result;
}

ScenePainter::Marker ScenePainter::removal(const Key & key) const
{
  Marker result;
  result.header.frame_id = config_.frame;
  result.ns = key.first;
  result.id = key.second;
  result.action = Marker::DELETE;
  return result;
}

void ScenePainter::advance(int64_t stamp_ns, MarkerArray & output)
{
  if (latest_ns_ && std::abs(stamp_ns - *latest_ns_) > kJump) {
    // Another scene has started. Nothing of the old picture is valid any more.
    ego_.clear();
    actors_.clear();
    shown_actors_.clear();
    waiting_events_.clear();
    waiting_windows_.clear();
    lasting_.clear();
    latest_actors_ns_.reset();
    latest_ns_.reset();
    Marker clear;
    clear.header.frame_id = config_.frame;
    clear.action = Marker::DELETEALL;
    output.markers.push_back(clear);
  }
  latest_ns_ = latest_ns_ ? std::max(*latest_ns_, stamp_ns) : stamp_ns;
}

void ScenePainter::extend(Path & path, int64_t stamp_ns, const Pose & pose) const
{
  path.push_back({stamp_ns, pose});
  while (path.front().stamp_ns < stamp_ns - config_.path_ns || path.size() > kMaxPath) {
    path.pop_front();
  }
}

void ScenePainter::draw_path(
  const std::string & ns, int32_t id, const Path & path, MarkerArray & output) const
{
  if (path.size() < 2) {
    return;
  }
  const bool ego = ns == "ego_path";
  auto line = marker(
    ns, id, Marker::LINE_STRIP, path.back().stamp_ns, ego ? 0.3 : 1.0, ego ? 0.6 : 0.6,
    ego ? 1.0 : 0.1);
  line.scale.x = 0.2;
  for (const auto & place : path) {
    line.points.push_back(point(place.pose.position.x, place.pose.position.y, kPathHeight));
  }
  output.markers.push_back(std::move(line));
}

const ScenePainter::Place * ScenePainter::place_at(int64_t stamp_ns) const
{
  const auto found = std::lower_bound(
    ego_.begin(), ego_.end(), stamp_ns,
    [](const Place & place, int64_t stamp) {return place.stamp_ns < stamp;});
  return found != ego_.end() && found->stamp_ns == stamp_ns ? &*found : nullptr;
}

ScenePainter::MarkerArray ScenePainter::add_odometry(const nav_msgs::msg::Odometry & odometry)
{
  MarkerArray output;
  const int64_t stamp = to_ns(odometry.header.stamp);
  const auto & pose = odometry.pose.pose;
  advance(stamp, output);
  if (!ego_.empty() && stamp <= ego_.back().stamp_ns) {
    return output;
  }
  extend(ego_, stamp, pose);

  const auto box = ego_box(config_.ego_front_m, config_.ego_rear_m);
  auto ego = marker("ego", 0, Marker::CUBE, stamp, 0.2, 0.5, 1.0);
  ego.pose.position = shifted(pose, box.center_x_m, 0.0, config_.ego_height_m / 2.0);
  ego.pose.orientation = pose.orientation;
  ego.scale.x = box.length_m;
  ego.scale.y = config_.ego_width_m;
  ego.scale.z = config_.ego_height_m;
  output.markers.push_back(std::move(ego));
  draw_path("ego_path", 0, ego_, output);

  if (!config_.title.empty()) {
    auto title = text(
      "title", 0, stamp, config_.title, shifted(pose, -9.0, 0.0, config_.ego_height_m + 3.0));
    title.scale.z = 1.6;
    output.markers.push_back(std::move(title));
  }

  // The lanes accompany the whole stored path, so that an earlier lane change stays readable.
  const double first_x = std::min(pose.position.x, ego_.front().pose.position.x);
  for (size_t i = 0; i < config_.lane_lines_m.size(); ++i) {
    auto line = marker(
      "lanes", static_cast<int32_t>(i), Marker::LINE_STRIP, stamp, 0.7, 0.7, 0.7);
    line.scale.x = 0.12;
    const double y = config_.lane_lines_m[i];
    line.points = {
      point(first_x - kLaneBehind, y, kLaneHeight),
      point(pose.position.x + kLaneAhead, y, kLaneHeight)};
    output.markers.push_back(std::move(line));
  }
  draw_known_events(output);
  output.markers.insert(output.markers.end(), lasting_.begin(), lasting_.end());
  return output;
}

ScenePainter::MarkerArray ScenePainter::add_actors(
  const sts_interfaces::msg::ActorStateArray & actors,
  const geometry_msgs::msg::TransformStamped & road_from_ego)
{
  MarkerArray output;
  const int64_t stamp = to_ns(actors.header.stamp);
  advance(stamp, output);
  if (latest_actors_ns_ && stamp <= *latest_actors_ns_) {
    return output;
  }
  latest_actors_ns_ = stamp;

  std::set<Key> shown;
  std::set<uint32_t> present;
  const auto show = [&](Marker && item) {
    shown.emplace(item.ns, item.id);
    output.markers.push_back(std::move(item));
  };
  for (const auto & actor : actors.actors) {
    const auto & size = actor.size;
    if (!finite(actor.position.x, actor.position.y, actor.position.z) ||
      !present.insert(actor.track_id).second)
    {
      continue;
    }
    const auto id = static_cast<int32_t>(actor.track_id);
    const bool has_yaw = actor.yaw_valid && std::isfinite(actor.yaw_rad);
    const bool has_size = actor.size_valid && finite(size.x, size.y, size.z) &&
      std::min({size.x, size.y, size.z}) > 0.0;
    Pose local;
    local.position = actor.position;
    tf2::Quaternion heading;
    heading.setRPY(0.0, 0.0, has_yaw ? actor.yaw_rad : 0.0);
    local.orientation = tf2::toMsg(heading);
    Pose road;
    tf2::doTransform(local, road, road_from_ego);
    extend(actors_[actor.track_id], stamp, road);

    // A box claims a size and a heading. Without both, a ball only says "here is something".
    const bool box = has_yaw && has_size;
    auto body = marker("actors", id, box ? Marker::CUBE : Marker::SPHERE, stamp, 1.0, 0.55, 0.1);
    body.pose = road;
    body.scale.x = box ? size.x : kUnknownSize;
    body.scale.y = box ? size.y : kUnknownSize;
    body.scale.z = box ? size.z : kUnknownSize;
    show(std::move(body));

    const double top = has_size ? size.z / 2.0 : kUnknownSize / 2.0;
    auto place = road.position;
    place.z += top + 1.2;
    show(text("actor_labels", id, stamp, "#" + std::to_string(actor.track_id), place));

    const auto & v = actor.velocity;
    if (actor.velocity_valid && finite(v.x, v.y, v.z) && std::hypot(v.x, v.y, v.z) > kSlowest) {
      // The velocity is over ground, but written along the axes of our own car.
      Pose ego;
      ego.orientation = road_from_ego.transform.rotation;
      const auto step = shifted(ego, v.x * kArrowSeconds, v.y * kArrowSeconds, v.z * kArrowSeconds);
      auto arrow = marker("actor_speeds", id, Marker::ARROW, stamp, 1.0, 0.9, 0.2);
      auto start = road.position;
      start.z += top + 0.2;
      arrow.points = {start, point(start.x + step.x, start.y + step.y, start.z + step.z)};
      arrow.scale.x = 0.2;
      arrow.scale.y = 0.5;
      arrow.scale.z = 0.7;
      show(std::move(arrow));
    }
    const size_t before = output.markers.size();
    draw_path("actor_paths", id, actors_[actor.track_id], output);
    if (output.markers.size() > before) {
      shown.emplace("actor_paths", id);
    }
  }
  for (const auto & key : shown_actors_) {
    if (shown.count(key) == 0) {
      output.markers.push_back(removal(key));
    }
  }
  shown_actors_ = std::move(shown);
  for (auto path = actors_.begin(); path != actors_.end(); ) {
    path = present.count(path->first) ? std::next(path) : actors_.erase(path);
  }
  return output;
}

ScenePainter::MarkerArray ScenePainter::add_ego_state(const sts_interfaces::msg::EgoState & state)
{
  MarkerArray output;
  const auto * place = place_at(to_ns(state.header.stamp));
  if (!state.velocity_valid || !std::isfinite(state.longitudinal_velocity_mps)) {
    output.markers.push_back(removal({"speed", 0}));
  } else if (place) {
    output.markers.push_back(
      text(
        "speed", 0, place->stamp_ns, format("%.0f km/h", 3.6 * state.longitudinal_velocity_mps),
        shifted(place->pose, 0.0, 0.0, config_.ego_height_m + 1.2)));
  }
  return output;
}

ScenePainter::MarkerArray ScenePainter::add_event(const sts_interfaces::msg::BrakeEvent & event)
{
  waiting_events_.push_back(event);
  if (waiting_events_.size() > kMaxWaiting) {
    waiting_events_.pop_front();
  }
  MarkerArray output;
  draw_known_events(output);
  return output;
}

ScenePainter::MarkerArray ScenePainter::add_window(
  const sts_interfaces::msg::ScenarioWindow & window)
{
  waiting_windows_.push_back(window);
  if (waiting_windows_.size() > kMaxWaiting) {
    waiting_windows_.pop_front();
  }
  MarkerArray output;
  draw_known_events(output);
  return output;
}

void ScenePainter::draw_known_events(MarkerArray & output)
{
  // A message can overtake the odometry. Wait until the picture has reached its moment.
  const auto reached = [this](const builtin_interfaces::msg::Time & stamp) {
    return !ego_.empty() && ego_.back().stamp_ns >= to_ns(stamp);
  };
  const auto keep = [&](Marker && item) {
    if (item.type == Marker::TEXT_VIEW_FACING) {
      item.scale.z = kBesideTextSize;
    }
    output.markers.push_back(item);
    lasting_.push_back(std::move(item));
    if (lasting_.size() > kMaxLasting) {
      output.markers.push_back(removal({lasting_.front().ns, lasting_.front().id}));
      lasting_.pop_front();
    }
  };
  while (!waiting_events_.empty() && reached(waiting_events_.front().header.stamp)) {
    const auto event = waiting_events_.front();
    waiting_events_.pop_front();
    const auto id = static_cast<int32_t>(event.event_id);
    const int64_t stamp = to_ns(event.header.stamp);
    auto line = marker("brakes", id, Marker::LINE_STRIP, stamp, 1.0, 0.1, 0.1);
    line.scale.x = 1.0;
    for (const auto & place : ego_) {
      if (place.stamp_ns >= to_ns(event.start_time) && place.stamp_ns <= to_ns(event.end_time)) {
        line.points.push_back(point(place.pose.position.x, place.pose.position.y, kBrakeHeight));
      }
    }
    if (line.points.size() < 2) {
      continue;
    }
    const auto first = line.points.front();
    keep(std::move(line));
    keep(text("brake_labels", id, stamp, describe(event), point(first.x, kBesideRoad, 1.0)));
  }
  while (!waiting_windows_.empty() && reached(waiting_windows_.front().header.stamp)) {
    const auto window = waiting_windows_.front();
    waiting_windows_.pop_front();
    const auto * place = place_at(to_ns(window.event.end_time));
    if (!place) {
      continue;
    }
    const auto id = static_cast<unsigned long long>(window.window_id);  // NOLINT(runtime/int)
    keep(
      text(
        "windows", static_cast<int32_t>(window.window_id), to_ns(window.header.stamp),
        format(
          "Window %llu: %s\n%zu samples", id, window.complete ? "complete" : "incomplete",
          window.ego_states.size()),
        point(place->pose.position.x, kBesideRoad, 1.0)));
  }
}

size_t ScenePainter::longest_path() const
{
  size_t result = ego_.size();
  for (const auto & path : actors_) {
    result = std::max(result, path.second.size());
  }
  return result;
}

}  // namespace sts_visualization_cpp
