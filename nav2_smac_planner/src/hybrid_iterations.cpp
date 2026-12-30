// SPDX-License-Identifier: Apache-2.0
#include <cmath>
#include <string>
#include "nav2_smac_planner/smac_planner_hybrid.hpp"

namespace nav2_smac_planner
{
void SmacPlannerHybrid::publishIterations(
  const geometry_msgs::msg::PoseStamped & start, const nav_msgs::msg::Path & path)
{
  using Marker = visualization_msgs::msg::Marker;
  using Point = geometry_msgs::msg::Point;
  const auto & search = _collision_checker.adaptive;
  visualization_msgs::msg::MarkerArray msg;
  msg.markers.reserve(6);
  const auto stamp = _clock->now();
  // Stable per-plugin namespaces replace previous results, including empty searches.
  auto add = [&](const char * name, int type, double size, float r, float g, float b) -> Marker & {
      auto & m = msg.markers.emplace_back();
      m.header.frame_id = _global_frame;
      m.header.stamp = stamp;
      m.ns = _name + "/" + name;
      m.type = type;
      m.pose.orientation.w = 1;
      m.scale.x = m.scale.y = m.scale.z = size;
      m.color.a = 0.94;
      m.color.r = r;
      m.color.g = g;
      m.color.b = b;
      return m;
    };
  auto & nodes = add("expanded", Marker::POINTS, 0.045, 0.2, 0.6, 1);
  auto & triggers = add("triggered", Marker::POINTS, 0.09, 1, 0.72, 0.05);
  auto & accepted = add("extra_valid", Marker::LINE_LIST, 0.025, 0.1, 1, 0.5);
  auto & rejected = add("extra_rejected", Marker::LINE_LIST, 0.018, 1, 0.22, 0.18);
  auto & route = add("result", Marker::LINE_STRIP, 0.055, 0.98, 0.98, 0.95);
  auto & label = add("summary", Marker::TEXT_VIEW_FACING, 0.18, 1, 1, 1);
  const auto & stats = search.stats;
  label.pose.position = start.pose.position;
  label.pose.position.z += 0.45;
  label.text = "expanded " + std::to_string(stats.expanded) + "  stride " +
    std::to_string(search.stride) + "  triggered " + std::to_string(stats.triggered) +
    "  used " + std::to_string(stats.used) + (path.poses.empty() ? "  FAILED" : "  OK");
  nodes.points.reserve(search.trace.size());
  nodes.colors.reserve(search.trace.size());
  for (const auto & t : search.trace) {
    Point p;
    p.x = _trace_origin_x + (t.x + 0.5) * _trace_resolution;
    p.y = _trace_origin_y + (t.y + 0.5) * _trace_resolution;
    p.z = 0.05;
    nodes.points.push_back(p);
    auto color = nodes.color;
    color.g = 0.25 + 0.75 * t.iteration / stats.expanded;
    nodes.colors.push_back(color);
    if (!t.attempts) {continue;}
    p.z = 0.08;
    triggers.points.push_back(p);
    for (size_t j = 0; j < search.arcs.size(); ++j) {
      if (!(t.attempts & (1u << j))) {continue;}
      const auto & arc = search.arcs[j];
      auto & line = (t.valid & (1u << j)) ? accepted : rejected;
      const double yaw = t.heading * _angle_bin_size;
      const double r = arc.radius * _trace_resolution;
      Point prev = p;
      for (int i = 1; i <= 3; ++i) {
        const double a = yaw + arc.bins * _angle_bin_size * i / 3;
        Point q = p;
        q.x += r * (std::sin(a) - std::sin(yaw));
        q.y += r * (std::cos(yaw) - std::cos(a));
        line.points.push_back(prev);
        line.points.push_back(q);
        prev = q;
      }
    }
  }
  if (path.poses.size() >= 2) {
    for (const auto & pose : path.poses) {
      auto p = pose.pose.position;
      p.z += 0.12;
      route.points.push_back(p);
    }
  }
  for (auto & m : msg.markers) {
    if (m.type != Marker::TEXT_VIEW_FACING && m.points.empty()) {m.action = Marker::DELETE;}
  }
  _iteration_publisher->publish(msg);
}
}  // namespace nav2_smac_planner
