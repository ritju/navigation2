// SPDX-License-Identifier: Apache-2.0
#ifndef NAV2_SMAC_PLANNER__ADAPTIVE_PRIMITIVES_HPP_
#define NAV2_SMAC_PLANNER__ADAPTIVE_PRIMITIVES_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

namespace nav2_smac_planner
{
enum class PrimitiveStatus : uint8_t
{
  Valid, Center, Footprint, Sweep, Unknown, Outside, Invalid, Visited, Unavailable, Count
};

inline bool isPhysicalCollision(PrimitiveStatus s)
{
  return s == PrimitiveStatus::Center || s == PrimitiveStatus::Footprint ||
         s == PrimitiveStatus::Sweep;
}

inline bool shouldSupplement(const PrimitiveStatus * group)
{
  return isPhysicalCollision(group[0]) + isPhysicalCollision(group[1]) +
         isPhysicalCollision(group[2]) >= 2;
}

// Keep the six original IDs stable. Each extra tier has four curved actions,
// ordered forward left/right, reverse left/right.
struct HybridAction
{
  static constexpr unsigned int none = std::numeric_limits<unsigned int>::max();
  static constexpr unsigned int first_extra = 6;
  static bool extra(unsigned int id) {return id != none && id >= first_extra;}
  static unsigned int base(unsigned int id)
  {
    if (!extra(id)) {return id;}
    const auto offset = (id - first_extra) % 4;
    return offset < 2 ? offset + 1 : offset + 2;
  }
  static bool straight(unsigned int id) {return base(id) % 3 == 0;}
  static bool reverse(unsigned int id) {return base(id) >= 3;}
};

struct AdaptiveOptions
{
  bool enabled{false};
  std::vector<double> angles{15.0, 10.0};
  bool valid() const
  {
    return !angles.empty() && angles.size() <= 2 &&
           std::all_of(angles.begin(), angles.end(), [](double a) {return a > 0 && a < 180;}) &&
           (angles.size() == 1 || angles[0] > angles[1]);
  }
};

struct ExtraArc
{
  int bins;
  double radius;  // Signed by steering side, in search cells.
  double dx, dy;  // Local frame, same chord length as the original straight action.
};

struct AdaptiveStats
{
  size_t expanded{0}, triggered{0}, samples{0}, improved{0}, used{0};
  std::array<size_t, 2> attempts{}, valid{};
  std::array<size_t, static_cast<size_t>(PrimitiveStatus::Count)> outcomes{};
};

struct ExpansionTrace
{
  size_t iteration;
  float x, y, heading;
  uint8_t attempts{0}, valid{0};
};

// Per checker, not part of the shared static Hybrid motion table.
struct AdaptiveSearch
{
  std::array<ExtraArc, 8> arcs{};
  unsigned int levels{0};
  AdaptiveStats stats;
  std::vector<ExpansionTrace> trace;
  size_t limit{0}, stride{1};

  void reset(size_t trace_limit)
  {
    stats = {};
    trace.clear();
    limit = trace_limit;
    stride = 1;
    if (limit) {trace.reserve(limit);}
  }

  // Preserve the first expansion and evenly thin old samples at the cap.
  ExpansionTrace * record(float x, float y, float heading)
  {
    const auto index = stats.expanded++;
    if (limit < 2 || index % stride != 0) {return nullptr;}
    if (trace.size() == limit) {
      size_t dst = 0;
      for (size_t i = 0; i < trace.size(); i += 2) {trace[dst++] = trace[i];}
      trace.resize(dst);
      stride *= 2;
      if (index % stride != 0) {return nullptr;}
    }
    trace.push_back({index + 1, x, y, heading});
    return &trace.back();
  }

  // At most two sin/cos pairs per request. Rotate only triggered candidates
  // using the existing heading table, so no extra per-node projection vector.
  void configure(
    const AdaptiveOptions & options, unsigned int headings, int base_bins,
    double chord, double min_radius)
  {
    levels = 0;
    if (!options.enabled) {return;}
    if (!options.valid() || !headings || !(chord > 0) || !std::isfinite(chord)) {
      throw std::invalid_argument("Invalid adaptive Hybrid angles or geometry");
    }
    for (double degrees : options.angles) {
      const int k = std::lround(degrees * headings / 360.0);
      if (k <= 0 || k >= base_bins || (levels && arcs[0].bins == k)) {continue;}
      const double angle = k * (2 * M_PI / headings);
      const double r = chord / (2 * std::sin(angle / 2));
      if (!std::isfinite(r) || r < min_radius) {continue;}
      const double x = r * std::sin(angle), y = r * (1 - std::cos(angle));
      for (int j = 0; j < 4; ++j) {
        const int gear = j < 2 ? 1 : -1;
        const int side = j % 2 ? -1 : 1;
        arcs[levels * 4 + j] = {gear * side * k, side * r, gear * x, side * y};
      }
      ++levels;
    }
  }
};
}  // namespace nav2_smac_planner
#endif  // NAV2_SMAC_PLANNER__ADAPTIVE_PRIMITIVES_HPP_
