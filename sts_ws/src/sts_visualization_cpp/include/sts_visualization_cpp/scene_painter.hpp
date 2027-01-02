// Copyright 2026 Hariharan Chandrasekaran
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef STS_VISUALIZATION_CPP__SCENE_PAINTER_HPP_
#define STS_VISUALIZATION_CPP__SCENE_PAINTER_HPP_

#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sts_interfaces/msg/actor_state_array.hpp"
#include "sts_interfaces/msg/brake_event.hpp"
#include "sts_interfaces/msg/ego_state.hpp"
#include "sts_interfaces/msg/scenario_window.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace sts_visualization_cpp
{

/// Name the first rule that an odometry message breaks, or return nothing.
std::optional<std::string> odometry_problem(const nav_msgs::msg::Odometry & odometry);

/// Describe the ego box along its own x axis, seen from the rear axle.
struct EgoBox
{
  double center_x_m;
  double length_m;
};

EgoBox ego_box(double front_m, double rear_m);

struct PainterConfig
{
  std::string frame;
  double ego_front_m;
  double ego_rear_m;
  double ego_width_m;
  double ego_height_m;
  std::vector<double> lane_lines_m;
  int64_t path_ns;
  /// Shown above the road. Empty for none.
  std::string title;
};

/// Turn messages into markers in the road frame. It never communicates and reads no clock.
class ScenePainter
{
public:
  using MarkerArray = visualization_msgs::msg::MarkerArray;

  explicit ScenePainter(PainterConfig config);

  MarkerArray add_odometry(const nav_msgs::msg::Odometry & odometry);
  /// The transform must belong to the stamp of the actor list.
  MarkerArray add_actors(
    const sts_interfaces::msg::ActorStateArray & actors,
    const geometry_msgs::msg::TransformStamped & road_from_ego);
  MarkerArray add_ego_state(const sts_interfaces::msg::EgoState & state);
  MarkerArray add_event(const sts_interfaces::msg::BrakeEvent & event);
  MarkerArray add_window(const sts_interfaces::msg::ScenarioWindow & window);

  /// Longest stored path, for checking that memory stays limited.
  size_t longest_path() const;

private:
  using Marker = visualization_msgs::msg::Marker;
  struct Place
  {
    int64_t stamp_ns;
    geometry_msgs::msg::Pose pose;
  };
  using Path = std::deque<Place>;
  using Key = std::pair<std::string, int32_t>;

  Marker marker(
    const std::string & ns, int32_t id, int32_t type, int64_t stamp_ns, float r, float g,
    float b) const;
  Marker text(
    const std::string & ns, int32_t id, int64_t stamp_ns, const std::string & content,
    const geometry_msgs::msg::Point & position) const;
  Marker removal(const Key & key) const;
  void advance(int64_t stamp_ns, MarkerArray & output);
  void extend(Path & path, int64_t stamp_ns, const geometry_msgs::msg::Pose & pose) const;
  void draw_path(const std::string & ns, int32_t id, const Path & path, MarkerArray & output) const;
  void draw_known_events(MarkerArray & output);
  const Place * place_at(int64_t stamp_ns) const;

  PainterConfig config_;
  std::optional<int64_t> latest_ns_;
  Path ego_;
  std::optional<int64_t> latest_actors_ns_;
  std::map<uint32_t, Path> actors_;
  std::set<Key> shown_actors_;
  std::deque<sts_interfaces::msg::BrakeEvent> waiting_events_;
  std::deque<sts_interfaces::msg::ScenarioWindow> waiting_windows_;
  // Sent again with each odometry message, so that a picture opened later shows them too.
  std::deque<Marker> lasting_;
};

}  // namespace sts_visualization_cpp

#endif  // STS_VISUALIZATION_CPP__SCENE_PAINTER_HPP_
