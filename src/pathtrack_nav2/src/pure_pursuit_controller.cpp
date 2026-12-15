#include "pathtrack_nav2/pure_pursuit_controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "angles/angles.h"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace pathtrack_nav2
{

void PurePursuitController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("PurePursuitController: 无法获取父节点");
  }
  logger_ = node->get_logger();
  tf_ = tf;
  costmap_ros_ = costmap_ros;

  nav2_util::declare_parameter_if_not_declared(
    node, name + ".desired_linear_vel", rclcpp::ParameterValue(0.25));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".lookahead_base", rclcpp::ParameterValue(0.30));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".lookahead_gain", rclcpp::ParameterValue(1.20));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".lookahead_min", rclcpp::ParameterValue(0.30));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".lookahead_max", rclcpp::ParameterValue(0.90));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".curvature_gain", rclcpp::ParameterValue(0.60));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".max_curvature", rclcpp::ParameterValue(4.0));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".max_lateral_accel", rclcpp::ParameterValue(0.60));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".max_yaw_rate", rclcpp::ParameterValue(1.20));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".max_accel", rclcpp::ParameterValue(0.40));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".max_decel", rclcpp::ParameterValue(0.50));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".control_period", rclcpp::ParameterValue(0.05));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".rotate_to_heading_min_angle", rclcpp::ParameterValue(0.785));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".rotate_to_heading_angular_vel", rclcpp::ParameterValue(0.50));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".goal_align_dist", rclcpp::ParameterValue(0.08));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".goal_align_yaw_tol", rclcpp::ParameterValue(0.0436));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".goal_align_angular_vel", rclcpp::ParameterValue(0.35));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".slow_down_distance", rclcpp::ParameterValue(0.25));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".min_speed", rclcpp::ParameterValue(0.04));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".blocked_cost", rclcpp::ParameterValue(253));

  node->get_parameter(name + ".desired_linear_vel", desired_linear_vel_);
  node->get_parameter(name + ".lookahead_base", lookahead_base_);
  node->get_parameter(name + ".lookahead_gain", lookahead_gain_);
  node->get_parameter(name + ".lookahead_min", lookahead_min_);
  node->get_parameter(name + ".lookahead_max", lookahead_max_);
  node->get_parameter(name + ".curvature_gain", curvature_gain_);
  node->get_parameter(name + ".max_curvature", max_curvature_);
  node->get_parameter(name + ".max_lateral_accel", max_lateral_accel_);
  node->get_parameter(name + ".max_yaw_rate", max_yaw_rate_);
  node->get_parameter(name + ".max_accel", max_accel_);
  node->get_parameter(name + ".max_decel", max_decel_);
  node->get_parameter(name + ".control_period", control_period_);
  node->get_parameter(
    name + ".rotate_to_heading_min_angle", rotate_to_heading_min_angle_);
  node->get_parameter(
    name + ".rotate_to_heading_angular_vel", rotate_to_heading_angular_vel_);
  node->get_parameter(name + ".goal_align_dist", goal_align_dist_);
  node->get_parameter(name + ".goal_align_yaw_tol", goal_align_yaw_tol_);
  node->get_parameter(name + ".goal_align_angular_vel", goal_align_angular_vel_);
  node->get_parameter(name + ".slow_down_distance", slow_down_distance_);
  node->get_parameter(name + ".min_speed", min_speed_);
  node->get_parameter(name + ".blocked_cost", blocked_cost_);

  // 跟踪参考路径（map 系原样），供闭环采集脚本计算横向/航向误差
  active_path_pub_ = node->create_publisher<nav_msgs::msg::Path>(
    "pathtrack/active_path", rclcpp::QoS(1).transient_local());
  telemetry_pub_ = node->create_publisher<std_msgs::msg::Float64MultiArray>(
    "pathtrack/telemetry", 10);

  RCLCPP_INFO(
    logger_,
    "PurePursuitController 已加载：巡航 %.2f m/s，前视 %.2f~%.2f m，曲率上限 %.2f 1/m",
    desired_linear_vel_, lookahead_min_, lookahead_max_, max_curvature_);
}

void PurePursuitController::cleanup()
{
  active_path_pub_.reset();
  telemetry_pub_.reset();
  has_plan_ = false;
  xy_.clear();
  s_.clear();
  heading_.clear();
  kappa_.clear();
}

void PurePursuitController::activate() {}
void PurePursuitController::deactivate() {}

void PurePursuitController::publishActivePath(const nav_msgs::msg::Path & path)
{
  if (active_path_pub_ && !path.poses.empty()) {
    active_path_pub_->publish(path);
  }
}

void PurePursuitController::setPlan(const nav_msgs::msg::Path & path)
{
  path_map_ = path;
  has_plan_ = !path.poses.empty();
  idx_ = 0;
  xy_.clear();
  s_.clear();
  heading_.clear();
  kappa_.clear();
  if (!has_plan_) {
    return;
  }
  publishActivePath(path);

  nav_msgs::msg::Path plan = path;
  const std::string target = costmap_ros_->getGlobalFrameID();
  if (!path.header.frame_id.empty() && path.header.frame_id != target) {
    try {
      const auto tf_msg = tf_->lookupTransform(
        target, path.header.frame_id, tf2::TimePointZero,
        tf2::durationFromSec(0.2));
      for (auto & p : plan.poses) {
        geometry_msgs::msg::PoseStamped out;
        tf2::doTransform(p, out, tf_msg);
        p = out;
      }
      plan.header.frame_id = target;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        logger_, *node_.lock()->get_clock(), 2000,
        "路径从 %s 变换到 %s 失败：%s（按原坐标系跟踪）",
        path.header.frame_id.c_str(), target.c_str(), ex.what());
    }
  }

  Polyline pts;
  pts.reserve(plan.poses.size());
  for (const auto & p : plan.poses) {
    pts.push_back({p.pose.position.x, p.pose.position.y});
  }
  xy_ = resample_arclength(pts, 0.01);
  s_ = cumulative_s(xy_);
  heading_ = point_headings(xy_);
  kappa_ = menger_curvature(xy_);
  goal_pose_ = plan.poses.back().pose;
  RCLCPP_INFO_THROTTLE(
    logger_, *node_.lock()->get_clock(), 2000,
    "[diag] setPlan: poses=%zu, resampled=%zu, total=%.2f m, 首点=(%.2f,%.2f) 末点=(%.2f,%.2f)",
    plan.poses.size(), xy_.size(), s_.back(),
    xy_.front()[0], xy_.front()[1], xy_.back()[0], xy_.back()[1]);
}

size_t PurePursuitController::nearestIndex(
  double x, double y, size_t hint) const
{
  if (xy_.empty()) {
    return 0;
  }
  const size_t lo = (hint > 20) ? hint - 20 : 0;
  const size_t hi = std::min(xy_.size(), hint + 400);
  size_t best = hint;
  double best_d = std::numeric_limits<double>::max();
  for (size_t i = lo; i < hi; ++i) {
    const double d = std::hypot(xy_[i][0] - x, xy_[i][1] - y);
    if (d < best_d) {
      best_d = d;
      best = i;
    }
  }
  if (best_d > 0.5) {                // 被恢复动作甩出窗口时退回全局搜索
    for (size_t i = 0; i < xy_.size(); ++i) {
      const double d = std::hypot(xy_[i][0] - x, xy_[i][1] - y);
      if (d < best_d) {
        best_d = d;
        best = i;
      }
    }
  }
  return best;
}

unsigned char PurePursuitController::costAt(double x, double y) const
{
  auto costmap = costmap_ros_->getCostmap();
  if (!costmap) {
    return 0;
  }
  unsigned int mx = 0;
  unsigned int my = 0;
  if (!costmap->worldToMap(x, y, mx, my)) {
    return 254;
  }
  return costmap->getCost(mx, my);
}

geometry_msgs::msg::TwistStamped PurePursuitController::zeroTwist()
{
  geometry_msgs::msg::TwistStamped cmd;
  auto node = node_.lock();
  cmd.header.stamp = node ? node->get_clock()->now() : rclcpp::Time(0);
  cmd.header.frame_id = costmap_ros_ ? costmap_ros_->getBaseFrameID() : "base_footprint";
  return cmd;
}

geometry_msgs::msg::TwistStamped PurePursuitController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("PurePursuitController: 父节点已失效");
  }
  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = node->get_clock()->now();
  cmd.header.frame_id = costmap_ros_->getBaseFrameID();

  if (!has_plan_ || xy_.size() < 2 || xy_.size() != s_.size()) {
    return cmd;
  }

  const double x = pose.pose.position.x;
  const double y = pose.pose.position.y;
  const double yaw = tf2::getYaw(pose.pose.orientation);
  const double v_cur = std::max(velocity.linear.x, 0.0);

  if (goal_checker &&
    goal_checker->isGoalReached(pose.pose, goal_pose_, velocity))
  {
    return cmd;
  }

  idx_ = nearestIndex(x, y, idx_);
  const double remaining = s_.back() - s_[idx_];
  const double h = heading_[idx_];
  const double e_y = -std::sin(h) * (x - xy_[idx_][0]) +
    std::cos(h) * (y - xy_[idx_][1]);
  const double e_th = wrap_angle(yaw - h);

  double v_cmd = 0.0;
  double w_cmd = 0.0;
  double ld_used = 0.0;
  double kappa_cmd = 0.0;

  if (remaining <= goal_align_dist_) {
    turn_sign_ = 0;
    // 终点段：停车并原地对齐路径末端朝向（= 目标朝向）。
    // e_th_goal = yaw - 目标朝向，减小它需要 w 取负号。
    const double e_th_goal = wrap_angle(yaw - tf2::getYaw(goal_pose_.orientation));
    if (std::abs(e_th_goal) > goal_align_yaw_tol_) {
      w_cmd = std::clamp(-1.5 * e_th_goal,
          -goal_align_angular_vel_, goal_align_angular_vel_);
    }
  } else if (remaining > 1.0 &&
    std::abs(e_th) > rotate_to_heading_min_angle_)
  {
    // 起步/大偏差：原地转向到路径切向（与 RPP 的 rotate_to_heading 语义一致）。
    // 不依赖当前速度：否则残余速度会让机器人"边蹭边走"，永远转不过 180° 掉头。
    // 方向：e_th = yaw - h，要减小它必须 w < 0；且一旦选定方向就锁到本次转向结束，
    // 避免航向误差跨 ±π 时符号翻转导致的左右摇摆（起点 180° 掉头必现）。
    v_cmd = 0.0;
    if (turn_sign_ == 0) {
      turn_sign_ = (e_th >= 0.0) ? -1 : 1;
    }
    const double mag = std::min(std::abs(e_th), M_PI);
    w_cmd = std::clamp(static_cast<double>(turn_sign_) * mag,
        -rotate_to_heading_angular_vel_, rotate_to_heading_angular_vel_);
  } else {
    turn_sign_ = 0;
    // 自适应前视
    double ld = lookahead_base_ + lookahead_gain_ * v_cur;
    ld = std::clamp(ld, lookahead_min_, lookahead_max_);
    ld /= (1.0 + curvature_gain_ * std::abs(kappa_[idx_]));
    ld = std::clamp(ld, 0.5 * lookahead_min_, lookahead_max_);

    size_t j = idx_;
    while (j + 1 < s_.size() && s_[j] - s_[idx_] < ld) {
      ++j;
    }
    // carrot 落在高代价/障碍上时收缩前视，避免切角贴墙
    for (int k = 0; k < 6 && j > idx_ + 1; ++k) {
      const size_t mid = idx_ + (j - idx_) / 2;
      if (static_cast<int>(costAt(xy_[j][0], xy_[j][1])) >= blocked_cost_ &&
        static_cast<int>(costAt(xy_[mid][0], xy_[mid][1])) >= blocked_cost_)
      {
        j = idx_ + std::max<size_t>(1, (j - idx_) * 3 / 4);
      } else {
        break;
      }
    }

    const double dx = xy_[j][0] - x;
    const double dy = xy_[j][1] - y;
    double dist = std::hypot(dx, dy);
    double alpha = 0.0;
    if (dist < 1e-3) {
      dist = 0.05;
    } else {
      alpha = wrap_angle(std::atan2(dy, dx) - yaw);
    }
    ld_used = std::max(dist, 0.05);
    kappa_cmd = std::clamp(2.0 * std::sin(alpha) / ld_used,
        -max_curvature_, max_curvature_);

    // 速度规划：巡航 / 弯道横向加速度 / 终点制动三者取小
    const double v_curve = std::sqrt(
      max_lateral_accel_ / std::max(std::abs(kappa_cmd), 1e-3));
    const double v_stop = std::sqrt(
      2.0 * max_decel_ * std::max(remaining - 0.03, 0.0));
    double v_target = std::min(
      {desired_linear_vel_ * speed_limit_ratio_, v_curve, v_stop});
    if (remaining < slow_down_distance_) {
      v_target = std::min(v_target, min_speed_);
    }
    // 直接下发目标速度：加/减速由 velocity_smoother (max_accel 1.0 m/s²) 负责。
    // 不能按「实测速度 + 单周期增量」积分：controller_server 传入的当前速度在本
    // 链路里恒 ≈0，会导致速度永久卡在一个加速度步长（0.02 m/s）。
    v_cmd = std::max(0.0, v_target);
    w_cmd = std::clamp(v_cmd * kappa_cmd, -max_yaw_rate_, max_yaw_rate_);
  }

  cmd.twist.linear.x = v_cmd;
  cmd.twist.angular.z = w_cmd;

  RCLCPP_INFO_THROTTLE(
    logger_, *node_.lock()->get_clock(), 2000,
    "[diag] idx=%zu/%zu remaining=%.2f e_y=%.3f e_th=%.1f° v=%.3f w=%.3f turn_sign=%d",
    idx_, xy_.size(), remaining, e_y, e_th * 180.0 / M_PI, v_cmd, w_cmd, turn_sign_);

  if (telemetry_pub_) {
    std_msgs::msg::Float64MultiArray msg;
    msg.data = {e_y, e_th, ld_used, kappa_cmd, remaining, v_cmd, w_cmd};
    telemetry_pub_->publish(msg);
  }
  return cmd;
}

void PurePursuitController::setSpeedLimit(
  const double & speed_limit, const bool & percentage)
{
  if (percentage) {
    speed_limit_ratio_ = std::clamp(speed_limit / 100.0, 0.0, 1.0);
  } else if (desired_linear_vel_ > 0.0) {
    speed_limit_ratio_ = std::clamp(speed_limit / desired_linear_vel_, 0.0, 1.0);
  }
}

}  // namespace pathtrack_nav2

PLUGINLIB_EXPORT_CLASS(
  pathtrack_nav2::PurePursuitController, nav2_core::Controller)
