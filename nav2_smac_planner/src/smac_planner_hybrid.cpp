// Copyright (c) 2020, Samsung Research America
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License. Reserved.

#include <sstream>
#include <string>
#include <memory>
#include <vector>
#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <functional>
#include <utility>

#include "Eigen/Core"
#include "nav2_smac_planner/smac_planner_hybrid.hpp"
#include "nav2_smac_planner/hybrid_heading_hint.hpp"
#include "nav2_smac_planner/footprint_sweep.hpp"

// #define BENCHMARK_TESTING

namespace nav2_smac_planner
{

using namespace std::chrono;  // NOLINT
using rcl_interfaces::msg::ParameterType;
using std::placeholders::_1;

namespace
{

constexpr double kSqrt2 = 1.4142135623730950488;

double wrapPi(double a)
{
  return std::remainder(a, 2.0 * M_PI);
}

double pathChordYaw(const nav_msgs::msg::Path & p)
{
  if (p.poses.size() < 2) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const auto & a = p.poses[p.poses.size() - 2].pose.position;
  const auto & b = p.poses.back().pose.position;
  return std::atan2(b.y - a.y, b.x - a.x);
}

void logHybridPathYaw(
  const rclcpp::Logger & logger,
  const char * stage,
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  const nav_msgs::msg::Path & plan,
  const char * model,
  bool smoother_on,
  float xy_tol_m,
  unsigned int goal_bin,
  double goal_bin_yaw)
{
  if (plan.poses.empty()) {
    RCLCPP_DEBUG(
      logger,
      "[Hybrid] 阶段=%s 结果为空，运动模型=%s 平滑=%s",
      stage, model, smoother_on ? "on" : "off");
    return;
  }
  const double start_yaw = tf2::getYaw(start.pose.orientation);
  const double goal_yaw = tf2::getYaw(goal.pose.orientation);
  const double path_start = tf2::getYaw(plan.poses.front().pose.orientation);
  const double path_end = tf2::getYaw(plan.poses.back().pose.orientation);
  const double chord = pathChordYaw(plan);
  const double xy_err = std::hypot(
    plan.poses.back().pose.position.x - goal.pose.position.x,
    plan.poses.back().pose.position.y - goal.pose.position.y);
  RCLCPP_DEBUG(
    logger,
    "[Hybrid] 阶段=%s 起点航向=%.3f 路径起始航向=%.3f 目标航向=%.3f 路径末端航向=%.3f 弦方向=%.3f "
    "末端误差=%.3f 弦方向误差=%.3f 末端弦方向差=%.3f 起点误差=%.3f "
    "位置误差=%.3f 容差=%.3f 目标角度栅格=%u 栅格航向=%.3f 模型=%s 平滑=%s 路径点=%zu",
    stage,
    start_yaw, path_start, goal_yaw, path_end, chord,
    wrapPi(path_end - goal_yaw),
    wrapPi(chord - goal_yaw),
    wrapPi(path_end - chord),
    wrapPi(path_start - start_yaw),
    xy_err, xy_tol_m, goal_bin, goal_bin_yaw,
    model, smoother_on ? "on" : "off", plan.poses.size());
}

inline bool roiCellTraversable(unsigned char cost, bool allow_unknown)
{
  if (cost == nav2_costmap_2d::NO_INFORMATION) {
    return allow_unknown;
  }
  if (cost == nav2_costmap_2d::LETHAL_OBSTACLE) {
    return false;
  }
  if (cost == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
    return false;
  }
  return true;
}

class ScopedHybridAStarLimits
{
public:
  explicit ScopedHybridAStarLimits(
    AStarAlgorithm<NodeHybrid> * astar,
    int baseline_iters,
    double baseline_time)
  : astar_(astar), baseline_iters_(baseline_iters), baseline_time_(baseline_time) {}

  ~ScopedHybridAStarLimits()
  {
    if (astar_) {
      astar_->setPlanningLimits(baseline_iters_, baseline_time_);
    }
  }

  void overrideLimits(int iters, double time_s)
  {
    if (astar_) {
      astar_->setPlanningLimits(iters, time_s);
    }
  }

  ScopedHybridAStarLimits(const ScopedHybridAStarLimits &) = delete;
  ScopedHybridAStarLimits & operator=(const ScopedHybridAStarLimits &) = delete;

private:
  AStarAlgorithm<NodeHybrid> * astar_;
  int baseline_iters_;
  double baseline_time_;
};

/**
 * Dijkstra on an 8-connected ROI: orthogonal edge cost = resolution (m),
 * diagonal = sqrt(2)*resolution. Diagonal steps require both axial bridge cells free.
 * @param out_cell_path_if_connected if non-null, on success cleared and filled map cells start->goal
 * @return true iff goal reached within ROI; then *out_shortest_meters is path length.
 */
bool roi8GridShortestPathMeters(
  nav2_costmap_2d::Costmap2D * costmap,
  const unsigned int mx_s, const unsigned int my_s,
  const unsigned int mx_g, const unsigned int my_g,
  const double roi_margin_m,
  const bool allow_unknown,
  double * out_shortest_meters,
  std::vector<std::pair<unsigned int, unsigned int>> * out_cell_path_if_connected = nullptr)
{
  if (!out_shortest_meters) {
    return false;
  }

  const double res = static_cast<double>(costmap->getResolution());
  const int size_x = static_cast<int>(costmap->getSizeInCellsX());
  const int size_y = static_cast<int>(costmap->getSizeInCellsY());
  if (size_x < 1 || size_y < 1) {
    return false;
  }

  const auto cell_ok = [&](const unsigned int mx, const unsigned int my) -> bool {
    return roiCellTraversable(costmap->getCost(mx, my), allow_unknown);
  };

  if (!cell_ok(mx_s, my_s) || !cell_ok(mx_g, my_g)) {
    return false;
  }

  const int imx_s = static_cast<int>(mx_s);
  const int imy_s = static_cast<int>(my_s);
  const int imx_g = static_cast<int>(mx_g);
  const int imy_g = static_cast<int>(my_g);

  const int margin_cells = std::max(1, static_cast<int>(std::ceil(roi_margin_m / res)));
  int rx0 = std::min(imx_s, imx_g) - margin_cells;
  int ry0 = std::min(imy_s, imy_g) - margin_cells;
  int rx1 = std::max(imx_s, imx_g) + margin_cells;
  int ry1 = std::max(imy_s, imy_g) + margin_cells;

  rx0 = std::max(rx0, 0);
  ry0 = std::max(ry0, 0);
  rx1 = std::min(rx1, size_x - 1);
  ry1 = std::min(ry1, size_y - 1);

  if (rx0 > rx1 || ry0 > ry1) {
    return false;
  }

  const int roi_w = rx1 - rx0 + 1;
  const int roi_h = ry1 - ry0 + 1;

  const int lsx = imx_s - rx0;
  const int lsy = imy_s - ry0;
  const int lgx = imx_g - rx0;
  const int lgy = imy_g - ry0;
  if (
    lsx < 0 || lsy < 0 || lsx >= roi_w || lsy >= roi_h ||
    lgx < 0 || lgy < 0 || lgx >= roi_w || lgy >= roi_h)
  {
    return false;
  }

  const std::size_t roi_cells = static_cast<std::size_t>(roi_w) * static_cast<std::size_t>(roi_h);
  const std::size_t start_lin = static_cast<std::size_t>(lsx + lsy * roi_w);
  const std::size_t goal_lin = static_cast<std::size_t>(lgx + lgy * roi_w);

  if (start_lin == goal_lin) {
    *out_shortest_meters = 0.0;
    if (out_cell_path_if_connected) {
      out_cell_path_if_connected->clear();
      out_cell_path_if_connected->emplace_back(mx_s, my_s);
    }
    return true;
  }

  static const int kDx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  static const int kDy[8] = {0, 0, 1, -1, 1, -1, 1, -1};

  using QElem = std::pair<double, std::size_t>;
  std::priority_queue<QElem, std::vector<QElem>, std::greater<QElem>> pq;

  constexpr std::size_t kNoParent = std::numeric_limits<std::size_t>::max();
  std::vector<double> dist(roi_cells, std::numeric_limits<double>::infinity());
  std::vector<std::size_t> parents(roi_cells, kNoParent);
  dist[start_lin] = 0.0;
  parents[start_lin] = start_lin;
  pq.emplace(0.0, start_lin);

  while (!pq.empty()) {
    const QElem top = pq.top();
    pq.pop();
    const double d_here = top.first;
    const std::size_t cur = top.second;
    if (d_here > dist[cur]) {
      continue;
    }
    if (cur == goal_lin) {
      *out_shortest_meters = d_here;
      if (out_cell_path_if_connected) {
        out_cell_path_if_connected->clear();
        std::vector<std::size_t> backwards;
        for (std::size_t at = cur; /**/; /**/) {
          backwards.push_back(at);
          if (at == start_lin) {
            break;
          }
          const std::size_t p = parents[at];
          if (p == kNoParent) {
            break;  // should not happen
          }
          at = p;
        }
        const std::size_t n_pts = backwards.size();
        out_cell_path_if_connected->reserve(n_pts);
        for (std::size_t ii = n_pts; ii-- > 0; ) {
          const std::size_t lin_idx = backwards[ii];
          const int ply = static_cast<int>(lin_idx) / roi_w;
          const int plx = static_cast<int>(lin_idx) - ply * roi_w;
          const unsigned int gmx = static_cast<unsigned int>(rx0 + plx);
          const unsigned int gmy = static_cast<unsigned int>(ry0 + ply);
          out_cell_path_if_connected->emplace_back(gmx, gmy);
        }
      }
      return true;
    }

    const int ly = static_cast<int>(cur) / roi_w;
    const int lx = static_cast<int>(cur) - ly * roi_w;
    const int gx_cell = rx0 + lx;
    const int gy_cell = ry0 + ly;

    for (int k = 0; k < 8; ++k) {
      const int ngx_i = gx_cell + kDx[k];
      const int ngy_i = gy_cell + kDy[k];
      if (ngx_i < rx0 || ngx_i > rx1 || ngy_i < ry0 || ngy_i > ry1) {
        continue;
      }
      const unsigned int ngx = static_cast<unsigned int>(ngx_i);
      const unsigned int ngy = static_cast<unsigned int>(ngy_i);
      if (!cell_ok(ngx, ngy)) {
        continue;
      }

      const int adx = kDx[k];
      const int ady = kDy[k];
      if (adx != 0 && ady != 0) {
        if (
          !cell_ok(static_cast<unsigned int>(gx_cell + adx), static_cast<unsigned int>(gy_cell)) ||
          !cell_ok(static_cast<unsigned int>(gx_cell), static_cast<unsigned int>(gy_cell + ady)))
        {
          continue;
        }
      }

      const double step = (adx != 0 && ady != 0) ? (res * kSqrt2) : res;
      const int nlx = ngx_i - rx0;
      const int nly = ngy_i - ry0;
      const std::size_t nidx = static_cast<std::size_t>(nlx + nly * roi_w);
      const double nd = d_here + step;
      if (nd < dist[nidx]) {
        dist[nidx] = nd;
        parents[nidx] = cur;
        pq.emplace(nd, nidx);
      }
    }
  }

  return false;
}

nav_msgs::msg::Path roiCellPathToNavPath(
  nav2_costmap_2d::Costmap2D * costmap,
  const std::vector<std::pair<unsigned int, unsigned int>> & cells,
  const std::string & frame_id,
  const rclcpp::Time & stamp)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = frame_id;
  path.header.stamp = stamp;

  geometry_msgs::msg::PoseStamped ps;
  ps.header = path.header;

  const std::size_t n = cells.size();
  if (n == 0) {
    return path;
  }

  path.poses.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    double wx = 0.0, wy = 0.0;
    costmap->mapToWorld(cells[i].first, cells[i].second, wx, wy);
    double yaw = 0.0;
    if (i + 1 < n) {
      double nx = 0.0, ny = 0.0;
      costmap->mapToWorld(cells[i + 1].first, cells[i + 1].second, nx, ny);
      yaw = std::atan2(ny - wy, nx - wx);
    } else if (i > 0) {
      double px = 0.0, py = 0.0;
      costmap->mapToWorld(cells[i - 1].first, cells[i - 1].second, px, py);
      yaw = std::atan2(wy - py, wx - px);
    }
    ps.pose.position.x = wx;
    ps.pose.position.y = wy;
    ps.pose.position.z = 0.0;
    ps.pose.orientation = getWorldOrientation(static_cast<float>(yaw));
    path.poses.push_back(ps);
  }
  return path;
}

}  // namespace

SmacPlannerHybrid::SmacPlannerHybrid()
: _a_star(nullptr),
  _collision_checker(nullptr, 1, nullptr),
  _smoother(nullptr),
  _costmap(nullptr),
  _costmap_downsampler(nullptr)
{
}

SmacPlannerHybrid::~SmacPlannerHybrid()
{
  RCLCPP_INFO(
    _logger, "销毁插件 %s ，类型为 SmacPlannerHybrid",
    _name.c_str());
}

void SmacPlannerHybrid::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, std::shared_ptr<tf2_ros::Buffer>/*tf*/,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  _node = parent;
  auto node = parent.lock();
  _logger = node->get_logger();
  _clock = node->get_clock();
  _costmap = costmap_ros->getCostmap();
  _costmap_ros = costmap_ros;
  _name = name;
  _global_frame = costmap_ros->getGlobalFrameID();
  footprint_back_x_ = 0.0;
  footprint_front_x_ = 0.0;

  RCLCPP_INFO(_logger, "配置中 %s ，类型为 SmacPlannerHybrid", name.c_str());

  int angle_quantizations;
  double analytic_expansion_max_length_m;
  bool smooth_path;

  // Keep the search and final verification windows consistent over a request.
  auto read_sweep = [&](const std::string & key, auto & value) {
      const auto param = name + "." + key;
      if (!node->has_parameter(param)) {
        rcl_interfaces::msg::ParameterDescriptor descriptor;
        descriptor.read_only = true;
        node->declare_parameter(param, value, descriptor);
      }
      node->get_parameter(param, value);
    };
  read_sweep("enable_adaptive_motion_primitives", _adaptive.enabled);
  read_sweep("adaptive_turn_angles_deg", _adaptive.angles);
  read_sweep("hybrid_iteration_marker_limit", _iteration_limit);
  if (!_adaptive.valid() || _iteration_limit < 0 || _iteration_limit == 1 ||
    _iteration_limit > 8192)
  {
    throw std::invalid_argument(
      "Expected one or two descending adaptive angles in (0,180) and marker limit 0 or [2,8192]");
  }
  read_sweep("enable_endpoint_sweep", _sweep.enabled);
  read_sweep("start_sweep_length", _sweep.start_length);
  read_sweep("goal_sweep_length", _sweep.goal_length);
  read_sweep("sweep_angle_threshold", _sweep.threshold);
  read_sweep("sweep_angle_step", _sweep.step);
  if (!_sweep.valid()) {
    throw std::invalid_argument("Invalid Hybrid endpoint lengths or sweep angles");
  }

  // General planner params
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".downsample_costmap", rclcpp::ParameterValue(false));
  node->get_parameter(name + ".downsample_costmap", _downsample_costmap);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".downsampling_factor", rclcpp::ParameterValue(1));
  node->get_parameter(name + ".downsampling_factor", _downsampling_factor);

  nav2_util::declare_parameter_if_not_declared(
    node, name + ".angle_quantization_bins", rclcpp::ParameterValue(72));
  node->get_parameter(name + ".angle_quantization_bins", angle_quantizations);
  if (angle_quantizations <= 0) {
    throw std::invalid_argument("angle_quantization_bins must be positive");
  }
  _angle_bin_size = 2.0 * M_PI / angle_quantizations;
  _angle_quantizations = static_cast<unsigned int>(angle_quantizations);

  nav2_util::declare_parameter_if_not_declared(
    node, name + ".tolerance", rclcpp::ParameterValue(0.25));
  _tolerance = static_cast<float>(node->get_parameter(name + ".tolerance").as_double());
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".pending_goal_heading_tolerance", rclcpp::ParameterValue(-1.0));
  {
    double pending_heading = -1.0;
    node->get_parameter(name + ".pending_goal_heading_tolerance", pending_heading);
    setHybridPendingGoalHeadingTolerance(pending_heading);
  }

  nav2_util::declare_parameter_if_not_declared(
    node, name + ".allow_unknown", rclcpp::ParameterValue(true));
  node->get_parameter(name + ".allow_unknown", _allow_unknown);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".max_iterations", rclcpp::ParameterValue(1000000));
  node->get_parameter(name + ".max_iterations", _max_iterations);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".max_on_approach_iterations", rclcpp::ParameterValue(1000));
  node->get_parameter(name + ".max_on_approach_iterations", _max_on_approach_iterations);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".smooth_path", rclcpp::ParameterValue(true));
  node->get_parameter(name + ".smooth_path", smooth_path);

  nav2_util::declare_parameter_if_not_declared(
    node, name + ".minimum_turning_radius", rclcpp::ParameterValue(0.4));
  node->get_parameter(name + ".minimum_turning_radius", _minimum_turning_radius_global_coords);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".cache_obstacle_heuristic", rclcpp::ParameterValue(false));
  node->get_parameter(name + ".cache_obstacle_heuristic", _search_info.cache_obstacle_heuristic);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".reverse_penalty", rclcpp::ParameterValue(2.0));
  node->get_parameter(name + ".reverse_penalty", _search_info.reverse_penalty);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".change_penalty", rclcpp::ParameterValue(0.0));
  node->get_parameter(name + ".change_penalty", _search_info.change_penalty);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".non_straight_penalty", rclcpp::ParameterValue(1.2));
  node->get_parameter(name + ".non_straight_penalty", _search_info.non_straight_penalty);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".cost_penalty", rclcpp::ParameterValue(2.0));
  node->get_parameter(name + ".cost_penalty", _search_info.cost_penalty);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".retrospective_penalty", rclcpp::ParameterValue(0.015));
  node->get_parameter(name + ".retrospective_penalty", _search_info.retrospective_penalty);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".analytic_expansion_ratio", rclcpp::ParameterValue(3.5));
  node->get_parameter(name + ".analytic_expansion_ratio", _search_info.analytic_expansion_ratio);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".analytic_expansion_max_length", rclcpp::ParameterValue(3.0));
  node->get_parameter(name + ".analytic_expansion_max_length", analytic_expansion_max_length_m);
  _search_info.analytic_expansion_max_length =
    analytic_expansion_max_length_m / _costmap->getResolution();

  nav2_util::declare_parameter_if_not_declared(
    node, name + ".max_planning_time", rclcpp::ParameterValue(5.0));
  node->get_parameter(name + ".max_planning_time", _max_planning_time);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".tail_trim_length", rclcpp::ParameterValue(1.0));
  node->get_parameter(name + ".tail_trim_length", _tail_trim_length);
  if (_tail_trim_length < 0.0) {
    _tail_trim_length = 0.0;
  }

  nav2_util::declare_parameter_if_not_declared(
    node, name + ".enable_close_range_roi_budget", rclcpp::ParameterValue(false));
  node->get_parameter(name + ".enable_close_range_roi_budget", _enable_close_range_roi_budget);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".close_range_roi_margin", rclcpp::ParameterValue(5.0));
  node->get_parameter(name + ".close_range_roi_margin", _close_range_roi_margin);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".close_range_threshold", rclcpp::ParameterValue(25.0));
  node->get_parameter(name + ".close_range_threshold", _close_range_threshold_m);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".close_range_max_planning_time", rclcpp::ParameterValue(5.0));
  node->get_parameter(name + ".close_range_max_planning_time", _close_range_max_planning_time);
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".close_range_max_iterations", rclcpp::ParameterValue(250000));
  node->get_parameter(name + ".close_range_max_iterations", _close_range_max_iterations);

  nav2_util::declare_parameter_if_not_declared(
    node, name + ".lookup_table_size", rclcpp::ParameterValue(20.0));
  node->get_parameter(name + ".lookup_table_size", _lookup_table_size);

  nav2_util::declare_parameter_if_not_declared(
    node, name + ".motion_model_for_search", rclcpp::ParameterValue(std::string("DUBIN")));
  node->get_parameter(name + ".motion_model_for_search", _motion_model_for_search);
  _motion_model = fromString(_motion_model_for_search);
  if (_motion_model == MotionModel::UNKNOWN) {
    RCLCPP_WARN(
      _logger,
      "无法识别运动模型搜索类型，当前值为 '%s', "
      "valid options are MOORE, VON_NEUMANN, DUBIN, REEDS_SHEPP, STATE_LATTICE.",
      _motion_model_for_search.c_str());
  }

  if (_max_on_approach_iterations <= 0) {
    RCLCPP_INFO(
      _logger, "接近阶段迭代次数 <= 0，"
      "禁用容差和接近阶段迭代。");
    _max_on_approach_iterations = std::numeric_limits<int>::max();
  }

  if (_max_iterations <= 0) {
    RCLCPP_INFO(
      _logger, "最大迭代次数 <= 0，"
      "禁用最大迭代次数。");
    _max_iterations = std::numeric_limits<int>::max();
  }

  // convert to grid coordinates
  if (!_downsample_costmap) {
    _downsampling_factor = 1;
  }
  _search_info.minimum_turning_radius =
    _minimum_turning_radius_global_coords / (_costmap->getResolution() * _downsampling_factor);
  _lookup_table_dim =
    static_cast<float>(_lookup_table_size) /
    static_cast<float>(_costmap->getResolution() * _downsampling_factor);

  // Make sure its a whole number
  _lookup_table_dim = static_cast<float>(static_cast<int>(_lookup_table_dim));

  // Make sure its an odd number
  if (static_cast<int>(_lookup_table_dim) % 2 == 0) {
    RCLCPP_INFO(
      _logger,
      "启发式查找表尺寸为偶数（当前=%f），将增加 1 调整为奇数",
      _lookup_table_dim);
    _lookup_table_dim += 1.0;
  }

  // Initialize collision checker
  _collision_checker = GridCollisionChecker(_costmap, _angle_quantizations, node);
  _collision_checker.setFootprint(
    _costmap_ros->getRobotFootprint(),
    _costmap_ros->getUseRadius(),
    findCircumscribedCost(_costmap_ros));

  // 默认非窄通道：DUBIN（禁止倒车），并预计算两套启发式缓存供运行时切换
  _motion_model = MotionModel::DUBIN;
  _use_reeds_for_planning = false;
  _a_star = std::make_unique<AStarAlgorithm<NodeHybrid>>(_motion_model, _search_info);
  _a_star->initialize(
    _allow_unknown,
    _max_iterations,
    _max_on_approach_iterations,
    _max_planning_time,
    _lookup_table_dim,
    _angle_quantizations);
  buildMotionModelCaches();
  applyMotionModel(MotionModel::DUBIN);

  // Initialize path smoother
  if (smooth_path) {
    SmootherParams params;
    params.get(node, name);
    _smoother = std::make_unique<Smoother>(params);
    _smoother->initialize(_minimum_turning_radius_global_coords);
  }

  // Initialize costmap downsampler
  if (_downsample_costmap && _downsampling_factor > 1) {
    _costmap_downsampler = std::make_unique<CostmapDownsampler>();
    std::string topic_name = "downsampled_costmap";
    _costmap_downsampler->on_configure(
      node, _global_frame, topic_name, _costmap, _downsampling_factor);
  }

  if (_iteration_limit) {
    _iteration_publisher = node->create_publisher<visualization_msgs::msg::MarkerArray>(
      "planning_debug/hybrid_iterations", rclcpp::QoS(1).reliable().durability_volatile());
  }
  _raw_plan_publisher = node->create_publisher<nav_msgs::msg::Path>("unsmoothed_plan", 1);
  _roi_connectivity_path_publisher =
    node->create_publisher<nav_msgs::msg::Path>("roi_connectivity_path", 1);

  // 订阅狭窄通道区域（TransientLocal：晚启动的节点也能收到最近一次发布）
  _narrow_passages_sub = node->create_subscription<garage_utils_msgs::msg::Polygons>(
    "/narrow_passages",
    rclcpp::QoS(1).transient_local().reliable(),
    std::bind(&SmacPlannerHybrid::narrowPassagesCallback, this, _1));
  _enable_backward_sub = node->create_subscription<std_msgs::msg::Bool>(
    "/enable_backward",
    rclcpp::QoS(1).transient_local().reliable(),
    std::bind(&SmacPlannerHybrid::enableBackwardCallback, this, _1));
  RCLCPP_INFO(
    _logger,
    "狭窄通道: 已订阅 /narrow_passages，默认非窄通道模式(DUBIN)");
  RCLCPP_INFO(_logger, "已订阅 /enable_backward，true 时强制 REEDS_SHEPP 倒车规划");

  RCLCPP_INFO(
    _logger, "插件配置完成：%s，类型为 SmacPlannerHybrid；"
    "最大迭代=%i，接近阶段最大迭代=%i，%s；容差=%.2f；运动模型=%s。",
    _name.c_str(), _max_iterations, _max_on_approach_iterations,
    _allow_unknown ? "允许穿越未知区域" : "不允许穿越未知区域",
    _tolerance, toString(_motion_model).c_str());
}

void SmacPlannerHybrid::activate()
{
  RCLCPP_INFO(
    _logger, "激活插件 %s ，类型为 SmacPlannerHybrid",
    _name.c_str());
  if (_iteration_publisher) {_iteration_publisher->on_activate();}
  _raw_plan_publisher->on_activate();
  _roi_connectivity_path_publisher->on_activate();
  if (_costmap_downsampler) {
    _costmap_downsampler->on_activate();
  }
  auto node = _node.lock();
  // Add callback for dynamic parameters
  _dyn_params_handler = node->add_on_set_parameters_callback(
    std::bind(&SmacPlannerHybrid::dynamicParametersCallback, this, _1));
}

void SmacPlannerHybrid::deactivate()
{
  RCLCPP_INFO(
    _logger, "停用插件 %s ，类型为 SmacPlannerHybrid",
    _name.c_str());
  if (_iteration_publisher) {_iteration_publisher->on_deactivate();}
  _raw_plan_publisher->on_deactivate();
  _roi_connectivity_path_publisher->on_deactivate();
  if (_costmap_downsampler) {
    _costmap_downsampler->on_deactivate();
  }
  _dyn_params_handler.reset();
}

void SmacPlannerHybrid::cleanup()
{
  RCLCPP_INFO(
    _logger, "清理插件 %s ，类型为 SmacPlannerHybrid",
    _name.c_str());
  _a_star.reset();
  _smoother.reset();
  if (_costmap_downsampler) {
    _costmap_downsampler->on_cleanup();
    _costmap_downsampler.reset();
  }
  if (_iteration_publisher) {_iteration_publisher.reset();}
  _raw_plan_publisher.reset();
  _roi_connectivity_path_publisher.reset();
  _narrow_passages_sub.reset();
  _enable_backward_sub.reset();
  _narrow_polygons.clear();
  _narrow_polygons_received = false;
  _latched_narrow_passage = false;
  _use_reeds_for_planning = false;
  _motion_model_caches_built = false;
  {
    std::lock_guard<std::mutex> lock(_enable_backward_mutex);
    _enable_backward_cmd_ = false;
    _enable_backward_cmd_received_ = false;
  }
}

// =============================================================================
// 狭窄通道全局规划：订阅 /narrow_passages，按 latch 切换 DUBIN / REEDS_SHEPP
// =============================================================================

void SmacPlannerHybrid::enableBackwardCallback(const std_msgs::msg::Bool::SharedPtr msg)
{
  if (!msg) {
    return;
  }
  std::lock_guard<std::mutex> lock(_enable_backward_mutex);
  _enable_backward_cmd_ = msg->data;
  _enable_backward_cmd_received_ = true;
  RCLCPP_INFO(
    _logger,
    "/enable_backward: %s（%s）",
    msg->data ? "true" : "false",
    msg->data ? "强制倒车 REEDS_SHEPP" : "回退窄通道判断");
}

void SmacPlannerHybrid::narrowPassagesCallback(
  const garage_utils_msgs::msg::Polygons::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(_narrow_polygons_mutex);
  _narrow_polygons_received = true;
  _narrow_polygons = msg->polygons;
  if (_narrow_polygons.empty()) {
    _latched_narrow_passage = false;
    RCLCPP_WARN(
      _logger,
      "狭窄通道: 收到空的 /narrow_passages，切换为非窄通道模式(DUBIN)");
  } else {
    RCLCPP_INFO(
      _logger,
      "狭窄通道: 更新 /narrow_passages，多边形数量=%zu",
      _narrow_polygons.size());
  }
}

bool SmacPlannerHybrid::narrowPolygonsAvailable() const
{
  std::lock_guard<std::mutex> lock(_narrow_polygons_mutex);
  return _narrow_polygons_received && !_narrow_polygons.empty();
}

bool SmacPlannerHybrid::isPointInNarrowPassage(const double x, const double y) const
{
  // 射线法判断点是否在多边形内
  std::lock_guard<std::mutex> lock(_narrow_polygons_mutex);
  for (const auto & polygon : _narrow_polygons) {
    if (polygon.points.size() < 3) {
      continue;
    }
    bool inside = false;
    size_t j = polygon.points.size() - 1;
    for (size_t i = 0; i < polygon.points.size(); ++i) {
      const auto & pi = polygon.points[i];
      const auto & pj = polygon.points[j];
      const bool intersect =
        ((pi.y > y) != (pj.y > y)) &&
        (x < (pj.x - pi.x) * (y - pi.y) / (pj.y - pi.y + 1e-9) + pi.x);
      if (intersect) {
        inside = !inside;
      }
      j = i;
    }
    if (inside) {
      return true;
    }
  }
  return false;
}

bool SmacPlannerHybrid::isFootprintFullyOutsideNarrowPassages(
  const geometry_msgs::msg::PoseStamped & pose) const
{
  std::lock_guard<std::mutex> lock(_narrow_polygons_mutex);
  if (!_narrow_polygons_received || _narrow_polygons.empty()) {
    return true;
  }
  const double yaw = tf2::getYaw(pose.pose.orientation);
  const double cos_y = std::cos(yaw);
  const double sin_y = std::sin(yaw);
  const nav2_costmap_2d::Footprint footprint = _costmap_ros->getRobotFootprint();
  for (const auto & pt : footprint) {
    const double wx = pose.pose.position.x + pt.x * cos_y - pt.y * sin_y;
    const double wy = pose.pose.position.y + pt.x * sin_y + pt.y * cos_y;
    for (const auto & polygon : _narrow_polygons) {
      if (polygon.points.size() < 3) {
        continue;
      }
      bool inside = false;
      size_t j = polygon.points.size() - 1;
      for (size_t i = 0; i < polygon.points.size(); ++i) {
        const auto & pi = polygon.points[i];
        const auto & pj = polygon.points[j];
        const bool intersect =
          ((pi.y > wy) != (pj.y > wy)) &&
          (wx < (pj.x - pi.x) * (wy - pi.y) / (pj.y - pi.y + 1e-9) + pi.x);
        if (intersect) {
          inside = !inside;
        }
        j = i;
      }
      if (inside) {
        return false;
      }
    }
  }
  return true;
}

void SmacPlannerHybrid::updateNarrowPassageLatch(const geometry_msgs::msg::PoseStamped & start)
{
  const bool prev_latched = _latched_narrow_passage;
  if (!narrowPolygonsAvailable()) {
    _latched_narrow_passage = false;
    if (prev_latched) {
      RCLCPP_INFO(
        _logger,
        "狭窄通道: 无有效多边形，Latch 由 true 置 false（非窄通道模式）");
    }
    return;
  }
  // 进入条件（宽松）：base_link 中心点落入任一狭窄多边形
  if (isPointInNarrowPassage(start.pose.position.x, start.pose.position.y)) {
    _latched_narrow_passage = true;
    if (!prev_latched) {
      RCLCPP_INFO(
        _logger,
        "狭窄通道: base_link (%.2f, %.2f) 进入窄通道，Latch 置 true",
        start.pose.position.x, start.pose.position.y);
    }
    return;
  }
  // 退出条件（严格）：footprint 全部顶点均在所有多边形外
  if (isFootprintFullyOutsideNarrowPassages(start)) {
    _latched_narrow_passage = false;
    if (prev_latched) {
      RCLCPP_INFO(
        _logger,
        "狭窄通道: footprint 完全离开窄通道，Latch 由 true 置 false");
    }
  }
  // 否则保持 latch 不变（例如 base_link 已出但车尾仍在通道内）
}

bool SmacPlannerHybrid::isNarrowPassagePlanningActive(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal) const
{
  (void)start;
  if (!narrowPolygonsAvailable()) {
    return false;
  }
  return _latched_narrow_passage ||
         isPointInNarrowPassage(goal.pose.position.x, goal.pose.position.y);
}

void SmacPlannerHybrid::buildMotionModelCaches()
{
  unsigned int size_x = _costmap->getSizeInCellsX();
  unsigned int size_y = _costmap->getSizeInCellsY();
  unsigned int angle_quantizations = _angle_quantizations;
  SearchInfo search_info = _search_info;

  NodeHybrid::initMotionModel(
    MotionModel::DUBIN, size_x, size_y, angle_quantizations, search_info);
  NodeHybrid::precomputeDistanceHeuristic(
    _lookup_table_dim, MotionModel::DUBIN, angle_quantizations, search_info);
  _dubin_dist_heuristic_cache = NodeHybrid::dist_heuristic_lookup_table;
  _dubin_size_lookup_cache = NodeHybrid::size_lookup;

  NodeHybrid::initMotionModel(
    MotionModel::REEDS_SHEPP, size_x, size_y, angle_quantizations, search_info);
  NodeHybrid::precomputeDistanceHeuristic(
    _lookup_table_dim, MotionModel::REEDS_SHEPP, angle_quantizations, search_info);
  _reeds_dist_heuristic_cache = NodeHybrid::dist_heuristic_lookup_table;
  _reeds_size_lookup_cache = NodeHybrid::size_lookup;

  _motion_model_caches_built = true;
  RCLCPP_INFO(
    _logger,
    "狭窄通道: 已预计算 DUBIN / REEDS_SHEPP 两套距离启发式缓存 "
    "(lookup_dim=%.0f, angle_bins=%u)",
    _lookup_table_dim, _angle_quantizations);
}

void SmacPlannerHybrid::applyMotionModel(const MotionModel motion_model)
{
  // 从预计算缓存切换运动模型，避免每次 createPlan 重算启发式表
  if (!_motion_model_caches_built || !_a_star) {
    return;
  }
  unsigned int size_x = _costmap->getSizeInCellsX();
  unsigned int size_y = _costmap->getSizeInCellsY();
  unsigned int angle_quantizations = _angle_quantizations;
  SearchInfo search_info = _search_info;
  NodeHybrid::initMotionModel(motion_model, size_x, size_y, angle_quantizations, search_info);
  if (motion_model == MotionModel::DUBIN) {
    NodeHybrid::dist_heuristic_lookup_table = _dubin_dist_heuristic_cache;
    NodeHybrid::size_lookup = _dubin_size_lookup_cache;
  } else {
    NodeHybrid::dist_heuristic_lookup_table = _reeds_dist_heuristic_cache;
    NodeHybrid::size_lookup = _reeds_size_lookup_cache;
  }
  NodeHybrid::travel_distance_cost = NodeHybrid::motion_table.projections[0]._x;
  _motion_model = motion_model;
  _a_star->setMotionModel(motion_model);
}

nav_msgs::msg::Path SmacPlannerHybrid::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  std::lock_guard<std::mutex> lock_reinit(_mutex);
  auto & search = _collision_checker.adaptive;
  const bool trace = _iteration_publisher && _iteration_publisher->get_subscription_count() > 0;
  search.reset(trace ? _iteration_limit : 0);
  auto plan = createPlanLocked(start, goal);
  // Convert and publish only after releasing the costmap lock.
  if (trace) {publishIterations(start, plan);}
  return plan;
}

nav_msgs::msg::Path SmacPlannerHybrid::createPlanLocked(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  const double pending_heading_tol = getHybridPendingGoalHeadingTolerance();
  RCLCPP_DEBUG(
    _logger,
    "[Hybrid] 开始规划：起点=(%.3f, %.3f) 目标=(%.3f, %.3f) 航向容差=%.3f",
    start.pose.position.x, start.pose.position.y,
    goal.pose.position.x, goal.pose.position.y,
    pending_heading_tol);
  steady_clock::time_point a = steady_clock::now();

  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(_costmap->getMutex()));

  // --- 狭窄通道 / enable_backward：更新 latch 并按需切换运动模型 ---
  updateNarrowPassageLatch(start);
  const bool narrow_active = isNarrowPassagePlanningActive(start, goal);
  const bool goal_in_narrow = narrowPolygonsAvailable() &&
    isPointInNarrowPassage(goal.pose.position.x, goal.pose.position.y);
  bool enable_backward_cmd = false;
  bool enable_backward_cmd_received = false;
  {
    std::lock_guard<std::mutex> lock(_enable_backward_mutex);
    enable_backward_cmd = _enable_backward_cmd_;
    enable_backward_cmd_received = _enable_backward_cmd_received_;
  }
  const bool use_reeds = (enable_backward_cmd_received && enable_backward_cmd) ?
    true : narrow_active;
  if (use_reeds != _use_reeds_for_planning) {
    applyMotionModel(use_reeds ? MotionModel::REEDS_SHEPP : MotionModel::DUBIN);
    _use_reeds_for_planning = use_reeds;
    RCLCPP_INFO(
      _logger,
      "运动模型切换为 %s（倒车=%s，来源=%s）",
      use_reeds ? "REEDS_SHEPP" : "DUBIN",
      use_reeds ? "是" : "否",
      (enable_backward_cmd_received && enable_backward_cmd) ? "/enable_backward" :
      (narrow_active ? "narrow_passage" : "default"));
  }
  const bool backward_planning_active = enable_backward_cmd_received && enable_backward_cmd;
  RCLCPP_INFO_THROTTLE(
    _logger, *_clock, 2000,
    "规划模式: enable_backward=%s narrow_active=%s latched=%s goal_in=%s model=%s",
    backward_planning_active ? "是" : "否",
    narrow_active ? "是" : "否",
    _latched_narrow_passage ? "是" : "否",
    goal_in_narrow ? "是" : "否",
    _use_reeds_for_planning ? "REEDS_SHEPP" : "DUBIN");

  // Downsample costmap, if required
  nav2_costmap_2d::Costmap2D * costmap = _costmap;
  if (_costmap_downsampler) {
    costmap = _costmap_downsampler->downsample(_downsampling_factor);
    _collision_checker.setCostmap(costmap);
  }

  // Set collision checker and costmap information
  _collision_checker.setFootprint(
    _costmap_ros->getRobotFootprint(),
    _costmap_ros->getUseRadius(),
    findCircumscribedCost(_costmap_ros));
  _a_star->setCollisionChecker(&_collision_checker);

  nav_msgs::msg::Path plan;
  plan.header.stamp = _clock->now();
  plan.header.frame_id = _global_frame;
  geometry_msgs::msg::PoseStamped pose;
  pose.header = plan.header;
  pose.pose.position.z = 0.0;
  pose.pose.orientation.x = 0;
  pose.pose.orientation.y = 0;
  pose.pose.orientation.z = 0;
  pose.pose.orientation.w = 1;

  footprint_back_x_ = 0.0;
  footprint_front_x_ = 0.0;
  for (const auto & footprint : _costmap_ros->getRobotFootprint()) {
    footprint_back_x_ = std::min(footprint_back_x_, static_cast<double>(footprint.x));
    footprint_front_x_ = std::max(footprint_front_x_, static_cast<double>(footprint.x));
  }

  geometry_msgs::msg::Pose2D start_pose2d;
  start_pose2d.x = start.pose.position.x;
  start_pose2d.y = start.pose.position.y;
  start_pose2d.theta = tf2::getYaw(start.pose.orientation);
  double start_footprint_cost = _collision_checker.footprintCostAtPose(
    start_pose2d.x, start_pose2d.y, start_pose2d.theta, _costmap_ros->getRobotFootprint());
  if (start_footprint_cost == nav2_costmap_2d::LETHAL_OBSTACLE)
  {
    RCLCPP_WARN(_logger, "起点位姿 (%f, %f) 被占用！", start.pose.position.x, start.pose.position.y);
    throw std::runtime_error("无法生成规划，起点被占用！");
  }

  geometry_msgs::msg::Pose2D goal_pose2d;
  goal_pose2d.x = goal.pose.position.x;
  goal_pose2d.y = goal.pose.position.y;
  goal_pose2d.theta = tf2::getYaw(goal.pose.orientation);

  ScopedHybridAStarLimits limits_scope(_a_star.get(), _max_iterations, _max_planning_time);
  double smooth_budget_ceiling = _max_planning_time;

  unsigned int mx_s, my_s;
  if (!costmap->worldToMap(start.pose.position.x, start.pose.position.y, mx_s, my_s)) {
    throw std::runtime_error("起点位姿超出代价地图范围！");
  }
  const unsigned int orientation_bin_id = nearestStartBin(start_pose2d.theta, _angle_quantizations);
  const float start_x = continuousStartAxis(
    start_pose2d.x, costmap->getOriginX(), costmap->getResolution(), mx_s);
  const float start_y = continuousStartAxis(
    start_pose2d.y, costmap->getOriginY(), costmap->getResolution(), my_s);

  // Check the actual request -> search pose on the original map before expanding.
  // The final check still covers any changes made by smoothing or trimming.
  const float search_yaw = NodeHybrid::motion_table.getAngleFromBin(orientation_bin_id);
  pose.pose = getWorldCoords(start_x, start_y, costmap);
  pose.pose.orientation = getWorldOrientation(search_yaw);
  const auto footprint = _costmap_ros->getRobotFootprint();
  nav_msgs::msg::Path entry;
  entry.header = plan.header;
  entry.poses.push_back(pose);
  const auto link = sweep::checkEndpoints(
    *_costmap, footprint, _costmap_ros->getUseRadius(), start, entry, _allow_unknown, 0.0, 0.0);
  if (!link.clear()) {
    RCLCPP_WARN(
      _logger, "[HybridSweep] stage=start_link part=%s yaw_rad=[%.5f,%.5f] "
      "cost=%d cell=(%d,%d) resolution=%.6f",
      link.part, start_pose2d.theta, search_yaw, link.cost, link.mx, link.my,
      costmap->getResolution());
    return plan;
  }

  unsigned int mx_g, my_g;
  if (!costmap->worldToMap(
      goal.pose.position.x, goal.pose.position.y, mx_g, my_g))
  {
    throw std::runtime_error("目标位姿超出代价地图范围！");
  }
  double goal_orientation_bin = tf2::getYaw(goal.pose.orientation) / _angle_bin_size;
  while (goal_orientation_bin < 0.0) {
    goal_orientation_bin += static_cast<float>(_angle_quantizations);
  }
  if (goal_orientation_bin >= static_cast<float>(_angle_quantizations)) {
    goal_orientation_bin -= static_cast<float>(_angle_quantizations);
  }
  unsigned int goal_orientation_bin_id = static_cast<unsigned int>(floor(goal_orientation_bin));

  const bool viz_subs = static_cast<bool>(
    _roi_connectivity_path_publisher &&
    _roi_connectivity_path_publisher->get_subscription_count() > 0);
  const bool run_roi_grid = _enable_close_range_roi_budget || viz_subs;
  std::vector<std::pair<unsigned int, unsigned int>> roi_cell_path;

  if (run_roi_grid) {
    const double start_goal_dist_m =
      nav2_util::geometry_utils::euclidean_distance(start_pose2d, goal_pose2d);
    if (start_goal_dist_m < _close_range_threshold_m) {
      double roi_path_m = std::numeric_limits<double>::infinity();
      const bool roi_connected = roi8GridShortestPathMeters(
        costmap,
        mx_s, my_s, mx_g, my_g,
        _close_range_roi_margin,
        _allow_unknown,
        &roi_path_m,
        viz_subs ? &roi_cell_path : nullptr);

      if (_enable_close_range_roi_budget) {
        const bool apply_close_budget =
          roi_connected && std::isfinite(roi_path_m) && roi_path_m < _close_range_threshold_m;

        if (apply_close_budget) {
          int close_iters =
            (_close_range_max_iterations <= 0) ? std::numeric_limits<int>::max() :
            _close_range_max_iterations;
          limits_scope.overrideLimits(close_iters, _close_range_max_planning_time);
          smooth_budget_ceiling = _close_range_max_planning_time;
        }
      }

      if (viz_subs && roi_connected && !roi_cell_path.empty()) {
        auto roi_path_msg =
          roiCellPathToNavPath(costmap, roi_cell_path, _global_frame, _clock->now());
        _roi_connectivity_path_publisher->publish(roi_path_msg);
      }
    }
  }

  _collision_checker.beginSweep(_sweep, start.pose.position, goal.pose.position);
  const auto & motion = NodeHybrid::motion_table;
  auto & adaptive = _collision_checker.adaptive;
  adaptive.configure(
    _adaptive, motion.num_angle_quantization, motion.projections.at(1)._theta,
    motion.projections.front()._x, motion.min_turning_radius);
  if (_adaptive.enabled && !adaptive.levels) {
    RCLCPP_WARN_ONCE(_logger, "No distinct smaller Hybrid turn bins for the configured angles");
  }
  if (adaptive.limit) {
    _trace_origin_x = costmap->getOriginX();
    _trace_origin_y = costmap->getOriginY();
    _trace_resolution = costmap->getResolution();
  }
  _a_star->setStart(mx_s, my_s, orientation_bin_id);
  // Keep the graph key discrete. Only the pose used for projection carries sub-cell offsets.
  _a_star->getStart()->setPose({start_x, start_y, static_cast<float>(orientation_bin_id)});
  _a_star->setGoal(mx_g, my_g, goal_orientation_bin_id);
  _a_star->setGoalHeadingTolerance(pending_heading_tol);
  if (pending_heading_tol >= 0.0) {
    RCLCPP_DEBUG(
      _logger,
      "[Hybrid] 启用近距离目标航向约束：容差=%.3f rad，位置容差=%.3f m",
      pending_heading_tol, _tolerance);
  }

  // Compute plan
  NodeHybrid::CoordinateVector path;
  int num_iterations = 0;
  std::string error;
  try {
    if (!_a_star->createPath(
        path, num_iterations, _tolerance / static_cast<float>(costmap->getResolution())))
    {
      if (num_iterations < _a_star->getMaxIterations()) {
        error = std::string("未找到有效路径 ，起点 (") + std::to_string(start_pose2d.x) + "," + std::to_string(start_pose2d.y) + ")，目标 (" +
                std::to_string(goal_pose2d.x) + "," + std::to_string(goal_pose2d.y) + ")";
        if (pending_heading_tol >= 0.0) {
          error += " (XY+heading gate)";
        }
      } else {
        error = std::string("超过最大迭代次数 ，起点 (") + std::to_string(start_pose2d.x) + "," + std::to_string(start_pose2d.y) + ")，目标 (" +
                std::to_string(goal_pose2d.x) + "," + std::to_string(goal_pose2d.y) + ")";
      }
    }
  } catch (const std::runtime_error & e) {
    error = "使用无效： ";
    error += e.what();
  }

  const auto & a_stats = adaptive.stats;
  if (_adaptive.enabled) {
    RCLCPP_DEBUG(
      _logger, "[HybridAdaptive] expanded=%zu triggered=%zu center=%zu footprint=%zu sweep=%zu "
      "primary=%zu/%zu secondary=%zu/%zu samples=%zu improved=%zu used=%zu",
      a_stats.expanded, a_stats.triggered,
      a_stats.outcomes[static_cast<size_t>(PrimitiveStatus::Center)],
      a_stats.outcomes[static_cast<size_t>(PrimitiveStatus::Footprint)],
      a_stats.outcomes[static_cast<size_t>(PrimitiveStatus::Sweep)],
      a_stats.valid[0], a_stats.attempts[0], a_stats.valid[1], a_stats.attempts[1],
      a_stats.samples, a_stats.improved, a_stats.used);
  }
  const auto & stats = _collision_checker.sweepStats();
  RCLCPP_DEBUG(
    _logger, "[HybridSweep] iterations=%d primitives=%zu analytic=%zu samples=%zu "
    "rejected=%zu analytic_rejected=%zu",
    num_iterations, stats.primitives, stats.analytic, stats.samples,
    stats.rejected, stats.analytic_rejected);
  if (!error.empty()) {
    const auto & attempts = _collision_checker.startAttempts();
    if (num_iterations == 1 && attempts.front().reason) {
      constexpr const char * names[] = {
        "forward", "left", "right", "reverse", "reverse_left", "reverse_right"};
      std::ostringstream details;
      for (size_t i = 0; i < attempts.size(); ++i) {
        const auto & attempt = attempts[i];
        if (!attempt.reason) {break;}
        details << " " << names[i] << "=" << attempt.reason <<
          "(center=" << attempt.center << ",footprint=" << attempt.footprint << ")";
      }
      RCLCPP_WARN(
        _logger, "[HybridStart] iterations=1 model=%s resolution=%.6f cell=(%u,%u) "
        "grid=(%.5f,%.5f) yaw_rad=[%.5f,%.5f] bin=%u%s",
        toString(_motion_model).c_str(), costmap->getResolution(), mx_s, my_s, start_x, start_y,
        start_pose2d.theta, search_yaw, orientation_bin_id, details.str().c_str());
    }
    static const std::string kStartLethalMsg =
      "起点位于致命障碍物区域，无法生成可行规划。";
    if (error == ("使用无效： " + kStartLethalMsg)) {
      throw std::runtime_error(kStartLethalMsg);
    }

    RCLCPP_WARN(
      _logger,
      "%s：规划失败：%s。起点=(%.3f, %.3f) 目标=(%.3f, %.3f) 运动模型=%s 迭代=%d",
      _name.c_str(), error.c_str(), start_pose2d.x, start_pose2d.y,
      goal_pose2d.x, goal_pose2d.y, toString(_motion_model).c_str(), num_iterations);
    return plan;
  }

  // Convert to world coordinates
  plan.poses.reserve(path.size());
  for (int i = path.size() - 1; i >= 0; --i) {
    pose.pose = getWorldCoords(path[i].x, path[i].y, costmap);
    pose.pose.orientation = getWorldOrientation(path[i].theta);
    plan.poses.push_back(pose);
  }

  const double goal_bin_yaw =
    (static_cast<double>(goal_orientation_bin_id) + 0.5) * _angle_bin_size;
  logHybridPathYaw(
    _logger, "raw", start, goal, plan, toString(_motion_model).c_str(),
    static_cast<bool>(_smoother), _tolerance, goal_orientation_bin_id, goal_bin_yaw);

  // Publish raw path for debug
  if (_raw_plan_publisher->get_subscription_count() > 0) {
    _raw_plan_publisher->publish(plan);
  }

  // Find how much time we have left to do smoothing
  steady_clock::time_point b = steady_clock::now();
  duration<double> time_span = duration_cast<duration<double>>(b - a);
  double time_remaining = smooth_budget_ceiling - static_cast<double>(time_span.count());
  if (time_remaining < 0.0) {
    time_remaining = 0.0;
  }

#ifdef BENCHMARK_TESTING
  std::cout << "It took " << time_span.count() * 1000 <<
    " 毫秒，迭代次数为 " << num_iterations << " 次。" << std::endl;
#endif

  // Retain the actual search result. The smoother can overwrite both positions
  // and headings, including the Dubins boundary expansions.
  nav_msgs::msg::Path raw;
  const bool smoothing = _smoother && num_iterations > 1;
  bool smooth_ok = true;
  if (smoothing) {
    raw = plan;
    smooth_ok = _smoother->smooth(plan, costmap, time_remaining);
    logHybridPathYaw(
      _logger, "smooth", start, goal, plan, toString(_motion_model).c_str(),
      true, _tolerance, goal_orientation_bin_id, goal_bin_yaw);
  }

#ifdef BENCHMARK_TESTING
  steady_clock::time_point c = steady_clock::now();
  duration<double> time_span2 = duration_cast<duration<double>>(c - b);
  std::cout << "It took " << time_span2.count() * 1000 <<
    " milliseconds to smooth path." << std::endl;
#endif

  auto verified = [&](nav_msgs::msg::Path & candidate, const char * stage) {
      trimPathTail(candidate, costmap);
      const auto verify_start = steady_clock::now();
      const auto r = sweep::checkEndpoints(
        *_costmap, footprint, _costmap_ros->getUseRadius(), start, candidate, _allow_unknown,
        _sweep.start_length, _sweep.goal_length, a_stats.used != 0);
      if (a_stats.used) {
        RCLCPP_DEBUG(
          _logger, "[HybridAdaptive] full_check=%s clear=%d duration_ms=%.3f", stage,
          r.clear(), duration<double, std::milli>(steady_clock::now() - verify_start).count());
      }
      if (!r.clear()) {
        RCLCPP_WARN(
          _logger, "[HybridSweep] stage=%s part=%s to_index=%zu s_m=[%.3f,%.3f] "
          "yaw_rad=[%.4f,%.4f] cost=%d cell=(%d,%d)",
          stage, r.part, r.index, r.distance, r.end_distance, r.yaw_from, r.yaw_to,
          r.cost, r.mx, r.my);
      }
      return r.clear();
    };
  const bool use_smooth = smoothing && smooth_ok && verified(plan, "smoothed");
  if (!use_smooth) {
    if (smoothing) {plan = std::move(raw);}
    if (!verified(plan, "raw")) {
      plan.poses.clear();
      return plan;
    }
    if (smoothing) {
      RCLCPP_INFO(_logger, "[HybridSweep] fallback=raw smoother_success=%d", smooth_ok);
    }
  }
  logHybridPathYaw(
    _logger, "trim", start, goal, plan, toString(_motion_model).c_str(),
    use_smooth, _tolerance, goal_orientation_bin_id, goal_bin_yaw);
  const double total_sec = duration_cast<duration<double>>(steady_clock::now() - a).count();
  RCLCPP_INFO_THROTTLE(
    _logger, *_clock, 2000,
    "[Hybrid] 规划完成：耗时=%.3fs 迭代=%d 路径点=%zu 模型=%s 平滑=%s 起点=(%.2f, %.2f) 目标=(%.2f, %.2f)",
    total_sec, num_iterations, plan.poses.size(), toString(_motion_model).c_str(),
    use_smooth ? "是" : "否", start_pose2d.x, start_pose2d.y, goal_pose2d.x, goal_pose2d.y);
  return plan;
}

bool SmacPlannerHybrid::is_free(
  const geometry_msgs::msg::PoseStamped & pose,
  nav2_costmap_2d::Costmap2D * costmap) const
{
  if (!costmap) {
    return true;
  }
  unsigned int mx = 0;
  unsigned int my = 0;
  if (!costmap->worldToMap(pose.pose.position.x, pose.pose.position.y, mx, my)) {
    return false;
  }
  const unsigned char cost = costmap->getCost(mx, my);
  if (cost == nav2_costmap_2d::NO_INFORMATION) {
    return true;
  }
  return cost < nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
}

void SmacPlannerHybrid::trimPathTail(
  nav_msgs::msg::Path & plan,
  nav2_costmap_2d::Costmap2D * costmap)
{
  const int n = static_cast<int>(plan.poses.size());
  if (n <= 0 || !costmap) {
    return;
  }

  std::vector<double> prefix(static_cast<size_t>(n), 0.0);
  for (int i = 1; i < n; ++i) {
    const auto & a = plan.poses[static_cast<size_t>(i - 1)].pose.position;
    const auto & b = plan.poses[static_cast<size_t>(i)].pose.position;
    prefix[static_cast<size_t>(i)] =
      prefix[static_cast<size_t>(i - 1)] + std::hypot(b.x - a.x, b.y - a.y);
  }

  const double s_end = prefix.back();
  const double window = std::max(_tail_trim_length, 0.0);
  const double s_window_start = std::max(0.0, s_end - window);

  int i_win = 0;
  for (int i = 0; i < n; ++i) {
    if (prefix[static_cast<size_t>(i)] + 1e-9 >= s_window_start) {
      i_win = i;
      break;
    }
    i_win = i;
  }

  double vehicle_length = footprint_front_x_ - footprint_back_x_;
  if (vehicle_length < 1e-3 && _costmap_ros && _costmap_ros->getLayeredCostmap()) {
    vehicle_length = std::max(
      2.0 * _costmap_ros->getLayeredCostmap()->getInscribedRadius(), 0.5);
  }
  vehicle_length = std::max(vehicle_length, 1e-3);

  std::vector<int> samples;
  samples.push_back(i_win);
  double last_s = prefix[static_cast<size_t>(i_win)];
  for (int i = i_win + 1; i < n - 1; ++i) {
    if (prefix[static_cast<size_t>(i)] + 1e-9 >= last_s + vehicle_length) {
      samples.push_back(i);
      last_s = prefix[static_cast<size_t>(i)];
    }
  }
  if (samples.back() != n - 1) {
    samples.push_back(n - 1);
  }

  int keep = -1;
  for (int k = static_cast<int>(samples.size()) - 1; k >= 0; --k) {
    const int idx = samples[static_cast<size_t>(k)];
    if (is_free(plan.poses[static_cast<size_t>(idx)], costmap)) {
      keep = idx;
      break;
    }
  }

  if (keep < 0) {
    RCLCPP_WARN(
      _logger,
      "%s: 尾部窗口 (%.2fm) 没有中心线可通行位姿 (代价 < 253，跳过 255); "
      "returning empty plan.",
      _name.c_str(), window);
    plan.poses.clear();
    return;
  }

  if (keep < n - 1) {
    const std::size_t trimmed =
      static_cast<std::size_t>(n) - static_cast<std::size_t>(keep + 1);
    plan.poses.erase(
      plan.poses.begin() + keep + 1, plan.poses.end());
    RCLCPP_WARN(
      _logger,
      "%s: 裁剪了 %zu 个尾部位姿；最后可通行中心线索引=%d / %d.",
      _name.c_str(), trimmed, keep, n - 1);
  }
}

rcl_interfaces::msg::SetParametersResult
SmacPlannerHybrid::dynamicParametersCallback(std::vector<rclcpp::Parameter> parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  for (const auto & p : parameters) {
    if (p.get_name() == _name + ".enable_adaptive_motion_primitives" ||
      p.get_name() == _name + ".adaptive_turn_angles_deg" ||
      p.get_name() == _name + ".hybrid_iteration_marker_limit")
    {
      result.successful = false;
      result.reason = "Reconfigure the Hybrid planner to change adaptive or marker options";
      return result;
    }
    if (p.get_name() == _name + ".angle_quantization_bins" &&
      p.get_type() == ParameterType::PARAMETER_INTEGER && p.as_int() <= 0)
    {
      result.successful = false;
      result.reason = "angle_quantization_bins must be positive";
      return result;
    }
  }

  bool needs_locked_update = false;
  for (const auto & parameter : parameters) {
    if (parameter.get_name() == _name + ".pending_goal_heading_tolerance") {
      if (parameter.get_type() == ParameterType::PARAMETER_DOUBLE) {
        setHybridPendingGoalHeadingTolerance(parameter.as_double());
      }
    } else {
      needs_locked_update = true;
    }
  }
  if (!needs_locked_update) {
    return result;
  }

  std::lock_guard<std::mutex> lock_reinit(_mutex);

  bool reinit_collision_checker = false;
  bool reinit_a_star = false;
  bool reinit_downsampler = false;
  bool reinit_smoother = false;

  for (auto parameter : parameters) {
    const auto & type = parameter.get_type();
    const auto & name = parameter.get_name();

    if (type == ParameterType::PARAMETER_DOUBLE) {
      if (name == _name + ".max_planning_time") {
        reinit_a_star = true;
        _max_planning_time = parameter.as_double();
      } else if (name == _name + ".close_range_roi_margin") {
        _close_range_roi_margin = parameter.as_double();
      } else if (name == _name + ".close_range_threshold") {
        _close_range_threshold_m = parameter.as_double();
      } else if (name == _name + ".close_range_max_planning_time") {
        _close_range_max_planning_time = parameter.as_double();
      } else if (name == _name + ".tolerance") {
        _tolerance = static_cast<float>(parameter.as_double());
      } else if (name == _name + ".tail_trim_length") {
        _tail_trim_length = std::max(0.0, parameter.as_double());
      } else if (name == _name + ".lookup_table_size") {
        reinit_a_star = true;
        _lookup_table_size = parameter.as_double();
      } else if (name == _name + ".minimum_turning_radius") {
        reinit_a_star = true;
        if (_smoother) {
          reinit_smoother = true;
        }
        _minimum_turning_radius_global_coords = static_cast<float>(parameter.as_double());
      } else if (name == _name + ".reverse_penalty") {
        reinit_a_star = true;
        _search_info.reverse_penalty = static_cast<float>(parameter.as_double());
      } else if (name == _name + ".change_penalty") {
        reinit_a_star = true;
        _search_info.change_penalty = static_cast<float>(parameter.as_double());
      } else if (name == _name + ".non_straight_penalty") {
        reinit_a_star = true;
        _search_info.non_straight_penalty = static_cast<float>(parameter.as_double());
      } else if (name == _name + ".cost_penalty") {
        reinit_a_star = true;
        _search_info.cost_penalty = static_cast<float>(parameter.as_double());
      } else if (name == _name + ".analytic_expansion_ratio") {
        reinit_a_star = true;
        _search_info.analytic_expansion_ratio = static_cast<float>(parameter.as_double());
      } else if (name == _name + ".analytic_expansion_max_length") {
        reinit_a_star = true;
        _search_info.analytic_expansion_max_length =
          static_cast<float>(parameter.as_double()) / _costmap->getResolution();
      }
    } else if (type == ParameterType::PARAMETER_BOOL) {
      if (name == _name + ".downsample_costmap") {
        reinit_downsampler = true;
        _downsample_costmap = parameter.as_bool();
      } else if (name == _name + ".allow_unknown") {
        reinit_a_star = true;
        _allow_unknown = parameter.as_bool();
      } else if (name == _name + ".enable_close_range_roi_budget") {
        _enable_close_range_roi_budget = parameter.as_bool();
      } else if (name == _name + ".cache_obstacle_heuristic") {
        reinit_a_star = true;
        _search_info.cache_obstacle_heuristic = parameter.as_bool();
      } else if (name == _name + ".smooth_path") {
        if (parameter.as_bool()) {
          reinit_smoother = true;
        } else {
          _smoother.reset();
        }
      }
    } else if (type == ParameterType::PARAMETER_INTEGER) {
      if (name == _name + ".downsampling_factor") {
        reinit_a_star = true;
        reinit_downsampler = true;
        _downsampling_factor = parameter.as_int();
      } else if (name == _name + ".max_iterations") {
        reinit_a_star = true;
        _max_iterations = parameter.as_int();
        if (_max_iterations <= 0) {
          RCLCPP_INFO(
            _logger, "最大迭代次数 <= 0，"
            "禁用最大迭代次数。");
          _max_iterations = std::numeric_limits<int>::max();
        }
      } else if (name == _name + ".close_range_max_iterations") {
        _close_range_max_iterations = parameter.as_int();
      } else if (name == _name + ".max_on_approach_iterations") {
        reinit_a_star = true;
        _max_on_approach_iterations = parameter.as_int();
        if (_max_on_approach_iterations <= 0) {
          RCLCPP_INFO(
            _logger, "接近阶段迭代次数 <= 0，"
            "禁用容差和接近阶段迭代。");
          _max_on_approach_iterations = std::numeric_limits<int>::max();
        }
      } else if (name == _name + ".angle_quantization_bins") {
        reinit_collision_checker = true;
        reinit_a_star = true;
        int angle_quantizations = parameter.as_int();
        _angle_bin_size = 2.0 * M_PI / angle_quantizations;
        _angle_quantizations = static_cast<unsigned int>(angle_quantizations);
      }
    } else if (type == ParameterType::PARAMETER_STRING) {
      if (name == _name + ".motion_model_for_search") {
        reinit_a_star = true;
        _motion_model = fromString(parameter.as_string());
        if (_motion_model == MotionModel::UNKNOWN) {
          RCLCPP_WARN(
            _logger,
            "无法识别运动模型搜索类型，当前值为 '%s', "
            "valid options are MOORE, VON_NEUMANN, DUBIN, REEDS_SHEPP.",
            _motion_model_for_search.c_str());
        }
      }
    }
  }

  // Re-init if needed with mutex lock (to avoid re-init while creating a plan)
  if (reinit_a_star || reinit_downsampler || reinit_collision_checker || reinit_smoother) {
    // convert to grid coordinates
    if (!_downsample_costmap) {
      _downsampling_factor = 1;
    }
    _search_info.minimum_turning_radius =
      _minimum_turning_radius_global_coords / (_costmap->getResolution() * _downsampling_factor);
    _lookup_table_dim =
      static_cast<float>(_lookup_table_size) /
      static_cast<float>(_costmap->getResolution() * _downsampling_factor);

    // Make sure its a whole number
    _lookup_table_dim = static_cast<float>(static_cast<int>(_lookup_table_dim));

    // Make sure its an odd number
    if (static_cast<int>(_lookup_table_dim) % 2 == 0) {
      RCLCPP_INFO(
        _logger,
        "启发式查找表尺寸为偶数（当前=%f），将增加 1 调整为奇数",
        _lookup_table_dim);
      _lookup_table_dim += 1.0;
    }

    auto node = _node.lock();

    // Re-Initialize A* template
    if (reinit_a_star) {
      _a_star = std::make_unique<AStarAlgorithm<NodeHybrid>>(_motion_model, _search_info);
      _a_star->initialize(
        _allow_unknown,
        _max_iterations,
        _max_on_approach_iterations,
        _max_planning_time,
        _lookup_table_dim,
        _angle_quantizations);
      buildMotionModelCaches();
      applyMotionModel(
        _use_reeds_for_planning ? MotionModel::REEDS_SHEPP : MotionModel::DUBIN);
    }

    // Re-Initialize costmap downsampler
    if (reinit_downsampler) {
      if (_downsample_costmap && _downsampling_factor > 1) {
        std::string topic_name = "downsampled_costmap";
        _costmap_downsampler = std::make_unique<CostmapDownsampler>();
        _costmap_downsampler->on_configure(
          node, _global_frame, topic_name, _costmap, _downsampling_factor);
      }
    }

    // Re-Initialize collision checker
    if (reinit_collision_checker) {
      _collision_checker = GridCollisionChecker(_costmap, _angle_quantizations, node);
      _collision_checker.setFootprint(
        _costmap_ros->getRobotFootprint(),
        _costmap_ros->getUseRadius(),
        findCircumscribedCost(_costmap_ros));
    }

    // Re-Initialize smoother
    if (reinit_smoother) {
      SmootherParams params;
      params.get(node, _name);
      _smoother = std::make_unique<Smoother>(params);
      _smoother->initialize(_minimum_turning_radius_global_coords);
    }
  }
  result.successful = true;
  return result;
}

}  // namespace nav2_smac_planner

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(nav2_smac_planner::SmacPlannerHybrid, nav2_core::GlobalPlanner)
