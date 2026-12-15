#include "pathtrack_nav2/bspline_smoother.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace pathtrack_nav2
{

void BSplineSmoother::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_sub,
  std::shared_ptr<nav2_costmap_2d::FootprintSubscriber> /*footprint_sub*/)
{
  node_ = parent;
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("BSplineSmoother: 无法获取父节点");
  }
  logger_ = node->get_logger();
  tf_ = tf;
  costmap_sub_ = costmap_sub;

  nav2_util::declare_parameter_if_not_declared(
    node, name + ".max_curvature", rclcpp::ParameterValue(4.0));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".max_deviation", rclcpp::ParameterValue(0.08));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".dense_step", rclcpp::ParameterValue(0.01));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".min_node_spacing", rclcpp::ParameterValue(0.50));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".control_step", rclcpp::ParameterValue(0.40));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".endpoint_weight", rclcpp::ParameterValue(30.0));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".visible_step", rclcpp::ParameterValue(0.01));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".blocked_cost", rclcpp::ParameterValue(170));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".min_length", rclcpp::ParameterValue(0.50));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".lambda_candidates", rclcpp::ParameterValue(lambda_candidates_));

  node->get_parameter(name + ".max_curvature", max_curvature_);
  node->get_parameter(name + ".max_deviation", max_deviation_);
  node->get_parameter(name + ".dense_step", dense_step_);
  node->get_parameter(name + ".min_node_spacing", min_node_spacing_);
  node->get_parameter(name + ".control_step", control_step_);
  node->get_parameter(name + ".endpoint_weight", endpoint_weight_);
  node->get_parameter(name + ".visible_step", visible_step_);
  node->get_parameter(name + ".blocked_cost", blocked_cost_);
  node->get_parameter(name + ".min_length", min_length_);
  node->get_parameter(name + ".lambda_candidates", lambda_candidates_);

  status_pub_ = node->create_publisher<std_msgs::msg::String>(
    "pathtrack/smoother_status", rclcpp::QoS(2).transient_local());

  RCLCPP_INFO(
    logger_,
    "BSplineSmoother 已加载：曲率上限 %.2f 1/m，偏离上限 %.2f m，"
    "节点间距 %.2f m，控制步长 %.2f m，候选 %zu 个",
    max_curvature_, max_deviation_, min_node_spacing_, control_step_,
    lambda_candidates_.size());
}

void BSplineSmoother::cleanup()
{
  costmap_sub_.reset();
  status_pub_.reset();
}

bool BSplineSmoother::isFree(
  double x, double y, const nav2_costmap_2d::Costmap2D * costmap) const
{
  if (costmap == nullptr) {
    return true;                     // 无代价地图（离线对照）时不做碰撞过滤
  }
  unsigned int mx = 0;
  unsigned int my = 0;
  if (!costmap->worldToMap(x, y, mx, my)) {
    return false;                    // 越界按不可通行处理（未知区域视为障碍）
  }
  return static_cast<int>(costmap->getCost(mx, my)) < blocked_cost_;
}

bool BSplineSmoother::segmentFree(
  const Pt2 & a, const Pt2 & b, double step,
  const nav2_costmap_2d::Costmap2D * costmap) const
{
  if (costmap == nullptr) {
    return true;
  }
  const double len = std::hypot(b[0] - a[0], b[1] - a[1]);
  const int n = std::max(2, static_cast<int>(std::ceil(len / step)) + 1);
  for (int i = 0; i < n; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(n - 1);
    if (!isFree(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]), costmap)) {
      return false;
    }
  }
  return true;
}

Polyline BSplineSmoother::shortcut(
  const Polyline & pts, const nav2_costmap_2d::Costmap2D * costmap) const
{
  if (pts.size() < 3) {
    return pts;
  }
  Polyline out;
  out.push_back(pts.front());
  size_t i = 0;
  // 视线捷径限制单次跨度：20 m 栅格路径若每次都从终点回退尝试，可见性检查会
  // 退化到 O(n^2 · L/step)（实测 >3 s），这里限制 3 m 跨度并配合 2 cm 采样。
  const double max_span = 3.0;
  while (i + 1 < pts.size()) {
    size_t jmax = i + 1;
    while (jmax + 1 < pts.size() &&
      std::hypot(pts[jmax + 1][0] - pts[i][0],
      pts[jmax + 1][1] - pts[i][1]) <= max_span)
    {
      ++jmax;
    }
    size_t j = jmax;
    while (j > i + 1 && !segmentFree(pts[i], pts[j], 0.02, costmap)) {
      --j;
    }
    out.push_back(pts[j]);
    i = j;
  }

  // 合并过近节点：合并后弦不可见时保留原中间节点
  if (min_node_spacing_ <= 0.0 || out.size() < 3) {
    return out;
  }
  std::vector<size_t> keep{0};
  for (size_t k = 1; k + 1 < out.size(); ++k) {
    if (std::hypot(out[k][0] - out[keep.back()][0],
      out[k][1] - out[keep.back()][1]) >= min_node_spacing_)
    {
      keep.push_back(k);
    }
  }
  keep.push_back(out.size() - 1);
  Polyline merged;
  merged.push_back(out.front());
  for (size_t a = 0; a + 1 < keep.size(); ++a) {
    const size_t i0 = keep[a];
    const size_t i1 = keep[a + 1];
    if (segmentFree(out[i0], out[i1], visible_step_, costmap)) {
      merged.push_back(out[i1]);
    } else {
      merged.insert(merged.end(), out.begin() + static_cast<long>(i0 + 1),
        out.begin() + static_cast<long>(i1 + 1));
    }
  }
  return merged;
}

bool BSplineSmoother::smooth(
  nav_msgs::msg::Path & path, const rclcpp::Duration & max_time)
{
  if (path.poses.size() < 4) {
    return true;
  }
  const auto t_start = std::chrono::steady_clock::now();

  Polyline pts;
  pts.reserve(path.poses.size());
  for (const auto & p : path.poses) {
    pts.push_back({p.pose.position.x, p.pose.position.y});
  }
  const double raw_len = polyline_length(pts);
  if (raw_len < min_length_) {
    return true;
  }

  const std::shared_ptr<nav2_costmap_2d::Costmap2D> costmap_sp =
    costmap_sub_ ? costmap_sub_->getCostmap() : nullptr;
  const nav2_costmap_2d::Costmap2D * costmap = costmap_sp.get();

  const Polyline nodes = shortcut(pts, costmap);
  if (nodes.size() < 3) {
    return true;
  }
  const double nodes_len = polyline_length(nodes);

  // 控制点加密：路径很长时自动放大步长，避免法方程规模失控
  double control_step = std::max(control_step_, nodes_len / 220.0);
  const Polyline ctrl = densify(nodes, control_step);

  std::vector<Candidate> cands;
  cands.reserve(lambda_candidates_.size());
  for (double lambda : lambda_candidates_) {
    Candidate c;
    c.lambda = lambda;
    c.curve = fit_cubic_bspline(ctrl, lambda, dense_step_, endpoint_weight_);
    if (c.curve.size() < 3) {
      continue;
    }
    const auto kappa = menger_curvature(c.curve);
    double kmax = 0.0;
    for (double k : kappa) {
      kmax = std::max(kmax, std::abs(k));
    }
    c.max_curvature = kmax;
    c.deviation = max_deviation(c.curve, nodes, 0.05);
    c.length = polyline_length(c.curve);
    c.collision_free = true;
    if (costmap != nullptr) {
      for (size_t i = 0; i < c.curve.size(); i += 2) {
        if (!isFree(c.curve[i][0], c.curve[i][1], costmap)) {
          c.collision_free = false;
          break;
        }
      }
    }
    cands.push_back(std::move(c));

    if (max_time.seconds() > 0.0) {
      const double elapsed = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - t_start).count();
      if (elapsed > max_time.seconds()) {
        break;
      }
    }
  }
  if (cands.empty()) {
    return true;
  }

  const Candidate * best = nullptr;
  for (const auto & c : cands) {
    if (!c.collision_free) {
      continue;
    }
    const bool feasible = c.max_curvature <= max_curvature_ &&
      c.deviation <= max_deviation_;
    if (!feasible) {
      continue;
    }
    if (best == nullptr || c.max_curvature < best->max_curvature) {
      best = &c;
    }
  }
  bool feasible = best != nullptr;
  if (best == nullptr) {
    // 无完全可行解：取无碰撞里偏离最小的，仍然比原路径平滑
    for (const auto & c : cands) {
      if (!c.collision_free) {
        continue;
      }
      if (best == nullptr || c.deviation < best->deviation) {
        best = &c;
      }
    }
  }
  if (best == nullptr) {
    RCLCPP_WARN(
      logger_, "B 样条全部候选均碰撞（原路径 %.2f m），保留原始路径", raw_len);
    std_msgs::msg::String msg;
    msg.data = "{\"feasible\":false,\"reason\":\"all_collision\"}";
    if (status_pub_) {
      status_pub_->publish(msg);
    }
    return true;
  }

  // 用平滑曲线替换路径：保留首末位姿朝向（末端朝向 = 目标朝向，供控制器终点对齐）
  const auto stamp = path.header.stamp;
  std::vector<geometry_msgs::msg::PoseStamped> poses;
  poses.reserve(best->curve.size());
  const auto & head = path.poses.front();
  const auto & tail = path.poses.back();
  for (size_t i = 0; i < best->curve.size(); ++i) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = head.header;
    ps.header.stamp = stamp;
    ps.pose.position.x = best->curve[i][0];
    ps.pose.position.y = best->curve[i][1];
    ps.pose.position.z = 0.0;
    double yaw = 0.0;
    if (i + 1 < best->curve.size()) {
      yaw = std::atan2(best->curve[i + 1][1] - best->curve[i][1],
          best->curve[i + 1][0] - best->curve[i][0]);
    } else {
      yaw = tf2::getYaw(tail.pose.orientation);
    }
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    ps.pose.orientation = tf2::toMsg(q);
    poses.push_back(ps);
  }
  poses.back().pose.orientation = tail.pose.orientation;
  if (poses.size() > 2) {
    poses.front().pose.orientation = head.pose.orientation;
  }
  path.poses = std::move(poses);

  std::ostringstream oss;
  oss.setf(std::ios::fixed);
  oss.precision(4);
  oss << "{\"feasible\":" << (feasible ? "true" : "false")
      << ",\"lambda\":" << best->lambda
      << ",\"raw_length\":" << raw_len
      << ",\"smoothed_length\":" << best->length
      << ",\"max_curvature\":" << best->max_curvature
      << ",\"deviation\":" << best->deviation
      << ",\"nodes\":" << nodes.size()
      << ",\"candidates\":" << cands.size() << "}";
  std_msgs::msg::String msg;
  msg.data = oss.str();
  if (status_pub_) {
    status_pub_->publish(msg);
  }
  RCLCPP_INFO(
    logger_, "平滑完成 %s（原始 %.2f m）", oss.str().c_str(), raw_len);
  return true;
}

}  // namespace pathtrack_nav2

PLUGINLIB_EXPORT_CLASS(pathtrack_nav2::BSplineSmoother, nav2_core::Smoother)
