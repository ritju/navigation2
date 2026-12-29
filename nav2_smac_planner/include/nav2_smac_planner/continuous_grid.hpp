// Copyright 2026
// Licensed under the Apache License, Version 2.0
#ifndef NAV2_SMAC_PLANNER__CONTINUOUS_GRID_HPP_
#define NAV2_SMAC_PLANNER__CONTINUOUS_GRID_HPP_

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include "geometry_msgs/msg/pose.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"

namespace nav2_smac_planner
{
// The cell with index i spans [i - 0.5, i + 0.5). Check each axis before
// flattening the index, including the negative half of the first cell.
inline bool gridCell(
  double x, double y, const nav2_costmap_2d::Costmap2D * grid,
  unsigned int & mx, unsigned int & my)
{
  if (!(x >= -0.5 && x < grid->getSizeInCellsX() - 0.5 &&
    y >= -0.5 && y < grid->getSizeInCellsY() - 0.5))
  {
    return false;
  }
  mx = static_cast<unsigned int>(x + 0.5);
  my = static_cast<unsigned int>(y + 0.5);
  return true;
}

// A float rounding up to the exclusive upper edge must not change the
// cell selected by worldToMap() on the original double-precision request.
inline float continuousStartAxis(double world, double origin, double resolution, unsigned int cell)
{
  const float upper = static_cast<float>(cell) + 0.5f;
  const float coordinate = static_cast<float>((world - origin) / resolution - 0.5);
  return std::clamp(coordinate, upper - 1.0f, std::nextafter(upper, upper - 1.0f));
}

inline unsigned int nearestStartBin(double yaw, unsigned int bins)
{
  if (!bins || !std::isfinite(yaw)) {
    throw std::invalid_argument("Invalid Hybrid start heading or bin count");
  }
  double angle = std::fmod(yaw, 2.0 * M_PI);
  if (angle < 0.0) {angle += 2.0 * M_PI;}
  return static_cast<unsigned int>(std::lround(angle / (2.0 * M_PI / bins))) % bins;
}

// Integer coordinates denote cell centers. Keep sub-cell offsets in both
// collision checking and path conversion.
inline geometry_msgs::msg::Pose getWorldCoords(
  double mx, double my, const nav2_costmap_2d::Costmap2D * costmap)
{
  geometry_msgs::msg::Pose msg;
  msg.position.x =
    costmap->getOriginX() + (mx + 0.5) * costmap->getResolution();
  msg.position.y =
    costmap->getOriginY() + (my + 0.5) * costmap->getResolution();
  return msg;
}

}  // namespace nav2_smac_planner
#endif  // NAV2_SMAC_PLANNER__CONTINUOUS_GRID_HPP_
