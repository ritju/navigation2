// Copyright 2026
// Licensed under the Apache License, Version 2.0

#ifndef NAV2_SMAC_PLANNER__FOOTPRINT_SWEEP_HPP_
#define NAV2_SMAC_PLANNER__FOOTPRINT_SWEEP_HPP_

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav_msgs/msg/path.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

// Shared by Smac and PlannerServer without linking the plugin into the server.
// Callers hold the map lock and supply the padded footprint.
namespace nav2_smac_planner::sweep
{
enum class CheckStatus {Clear, Blocked, Outside, Invalid};

struct Result
{
  CheckStatus status{CheckStatus::Invalid};
  const char * part{"invalid"};
  int cost{-1};
  int mx{-1}, my{-1};
  geometry_msgs::msg::Point hit;
  size_t checked{0}, unknown{0};
  // Edge leading to path[index]. Index zero connects the request start.
  size_t index{0};
  double distance{0}, end_distance{0}, yaw_from{0}, yaw_to{0};
  bool clear() const {return status == CheckStatus::Clear;}
};

struct XY {double x, y;};
using Polygon = std::vector<XY>;

inline double cross(XY a, XY b, XY c)
{
  return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
}

// Convex hull also handles a segment or a single point.
inline Polygon hull(Polygon points)
{
  std::sort(
    points.begin(), points.end(), [](XY a, XY b) {
      return a.x < b.x || (a.x == b.x && a.y < b.y);
    });
  Polygon result;
  auto add = [&](XY p, size_t base) {
      while (result.size() >= base + 2 &&
        cross(result[result.size() - 2], result.back(), p) <= 0.0)
      {
        result.pop_back();
      }
      result.push_back(p);
    };
  for (auto p : points) {
    add(p, 0);
  }
  const size_t base = result.size() - 1;
  for (auto it = points.rbegin() + 1; it != points.rend(); ++it) {
    add(*it, base);
  }
  result.pop_back();
  return result;
}

struct State {double x, y, yaw;};
inline State state(const geometry_msgs::msg::PoseStamped & p)
{
  return {p.pose.position.x, p.pose.position.y, tf2::getYaw(p.pose.orientation)};
}

class Sweep
{
public:
  Sweep(const nav2_costmap_2d::Costmap2D & grid, bool straight, bool allow_unknown)
  : grid_(grid), strict_(straight), unknown_ok_(!straight && allow_unknown),
    res_(grid.getResolution()) {}

  bool setup(const nav2_costmap_2d::Footprint & footprint, bool use_radius)
  {
    if (footprint.size() < 3 || !std::isfinite(res_) || res_ <= 0 ||
      !grid_.getSizeInCellsX() || !grid_.getSizeInCellsY() ||
      !std::isfinite(grid_.getOriginX()) || !std::isfinite(grid_.getOriginY()))
    {
      return false;
    }
    for (const auto & p : footprint) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y)) {return false;}
      radius_ = std::max(radius_, std::hypot(p.x, p.y));
      body_.push_back({p.x, p.y});
    }
    body_ = hull(std::move(body_));
    if (body_.size() < 3 || !std::isfinite(radius_)) {return false;}
    if (use_radius) {
      // Circumscribe the padded circle (the costmap's sample vertices are inscribed).
      constexpr int n = 48;
      body_.clear();
      for (int i = 0; i < n; ++i) {
        double a = 2.0 * M_PI * i / n;
        double r = radius_ / std::cos(M_PI / n);
        body_.push_back({r * std::cos(a), r * std::sin(a)});
      }
      circular_ = true;
    }
    result.status = CheckStatus::Clear;
    result.part = "clear";
    return true;
  }

  bool link(State a, State b, const char * part)
  {
    if (!scan({{a.x, a.y}, {b.x, b.y}}, 0, "center", true)) {return false;}
    const double angle = circular_ ? 0.0 : std::remainder(b.yaw - a.yaw, 2 * M_PI);
    if (!bodySweep(a, b, angle, part)) {return false;}
    return std::abs(std::abs(angle) - M_PI) > 1e-9 || bodySweep(a, b, -angle, part);
  }

  Result result;

private:
  bool bodySweep(State a, State b, double delta, const char * part)
  {
    // Translation is exact. Bound the arc-to-chord error of each rotating
    // vertex by the sagitta of the outermost vertex, including in-place turns.
    int n = std::max(1, static_cast<int>(std::ceil(std::abs(delta) / 0.05)));
    double pad = radius_ * (1 - std::cos(delta / (2 * n)));
    Polygon both;
    both.reserve(2 * body_.size());
    auto add = [&](double t) {
        const double angle = circular_ ? 0.0 : a.yaw + delta * t;
        double c = std::cos(angle), s = std::sin(angle);
        double x = a.x + t * (b.x - a.x), y = a.y + t * (b.y - a.y);
        for (auto p : body_) {
          both.push_back({x + c * p.x - s * p.y, y + s * p.x + c * p.y});
        }
      };
    for (int i = 0; i < n; ++i) {
      both.clear();
      add(static_cast<double>(i) / n);
      add(static_cast<double>(i + 1) / n);
      if (!scan(hull(both), pad, part, false)) {return false;}
    }
    return true;
  }

  // Clip a convex polygon (or the center line) to each closed grid row.
  // Expanding the strip and x interval covers the rotation error conservatively.
  bool scan(Polygon poly, double pad, const char * part, bool center)
  {
    constexpr double eps = 1e-9;
    const double expand = pad / res_ + eps;
    const double width = grid_.getSizeInCellsX(), height = grid_.getSizeInCellsY();
    double ymin = height, ymax = 0;
    for (auto & p : poly) {
      p.x = (p.x - grid_.getOriginX()) / res_;
      p.y = (p.y - grid_.getOriginY()) / res_;
      if (!(p.x >= pad / res_ && p.y >= pad / res_ &&
        p.x + pad / res_ < width && p.y + pad / res_ < height))
      {
        result.part = part;
        result.status = CheckStatus::Outside;
        result.hit.x = grid_.getOriginX() + p.x * res_;
        result.hit.y = grid_.getOriginY() + p.y * res_;
        return false;
      }
      ymin = std::min(ymin, p.y);
      ymax = std::max(ymax, p.y);
    }
    int first = std::max(0.0, std::floor(ymin - expand));
    int last = std::min(height - 1, std::floor(ymax + expand));
    for (int row = first; row <= last; ++row) {
      double lo = row - expand, hi = row + 1 + expand;
      double xmin = width, xmax = -1;
      auto include = [&](double x) {
          xmin = std::min(xmin, x);
          xmax = std::max(xmax, x);
        };
      XY prev = poly.back();
      for (auto p : poly) {
        if (p.y >= lo && p.y <= hi) {include(p.x);}
        for (double y : {lo, hi}) {
          if ((prev.y < y && p.y > y) || (prev.y > y && p.y < y)) {
            include(prev.x + (p.x - prev.x) * ((y - prev.y) / (p.y - prev.y)));
          }
        }
        prev = p;
      }
      if (xmax < xmin) {continue;}
      int left = std::max(0.0, std::floor(xmin - expand));
      int right = std::min(width - 1, std::floor(xmax + expand));
      for (int col = left; col <= right; ++col) {
        ++result.checked;
        const auto cost = grid_.getCost(col, row);
        if (cost == nav2_costmap_2d::NO_INFORMATION) {
          ++result.unknown;
          if (unknown_ok_) {continue;}
        } else if (cost < nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE ||
          (!strict_ && !center && cost == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE))
        {
          continue;
        }
        result.status = CheckStatus::Blocked;
        result.part = part;
        result.cost = cost;
        result.mx = col;
        result.my = row;
        grid_.mapToWorld(col, row, result.hit.x, result.hit.y);
        return false;
      }
    }
    return true;
  }

  const nav2_costmap_2d::Costmap2D & grid_;
  bool strict_, unknown_ok_;
  double res_, radius_{0};
  Polygon body_;
  bool circular_{false};
};

// Include every edge touching either arc-length window, including stationary
// rotations and the connection from the actual start to the first grid pose.
inline Result checkEndpoints(
  const nav2_costmap_2d::Costmap2D & grid, const nav2_costmap_2d::Footprint & footprint,
  bool use_radius, const geometry_msgs::msg::PoseStamped & start,
  const nav_msgs::msg::Path & path, bool allow_unknown, double start_length, double goal_length,
  bool whole_path = false)
{
  Sweep sweep(grid, false, allow_unknown);
  if (path.poses.empty() || (!start.header.frame_id.empty() &&
    start.header.frame_id != path.header.frame_id) || !sweep.setup(footprint, use_radius))
  {
    return Result();
  }
  const auto valid = [](const auto & pose) {
      const auto & q = pose.orientation;
      const double n = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
      return std::isfinite(pose.position.x) && std::isfinite(pose.position.y) &&
             std::isfinite(n) && n > 1e-12;
    };
  if (!valid(start.pose)) {return Result();}
  std::vector<double> distances{0.0};
  distances.reserve(path.poses.size() + 1);
  auto prev = start.pose.position;
  for (const auto & p : path.poses) {
    if (!valid(p.pose) || (!p.header.frame_id.empty() && p.header.frame_id != path.header.frame_id)) {
      return Result();
    }
    const auto & point = p.pose.position;
    distances.push_back(distances.back() + std::hypot(point.x - prev.x, point.y - prev.y));
    prev = point;
  }
  for (size_t i = 0; i < path.poses.size(); ++i) {
    if (!whole_path && distances[i] > start_length && distances.back() - distances[i + 1] > goal_length) {
      continue;
    }
    const State a = state(i ? path.poses[i - 1] : start);
    const State b = state(path.poses[i]);
    if (!sweep.link(a, b, "body")) {
      auto & r = sweep.result;
      r.index = i;
      r.distance = distances[i];
      r.end_distance = distances[i + 1];
      r.yaw_from = a.yaw;
      r.yaw_to = b.yaw;
      break;
    }
  }
  return sweep.result;
}
}  // namespace nav2_smac_planner::sweep
#endif  // NAV2_SMAC_PLANNER__FOOTPRINT_SWEEP_HPP_
