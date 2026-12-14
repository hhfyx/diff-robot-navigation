#include "latched_goal_shim/latched_goal_shim.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "angles/angles.h"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace latched_goal_shim
{

void LatchedGoalShim::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("LatchedGoalShim: 无法获取父节点");
  }
  clock_ = node->get_clock();
  tf_ = tf;

  nav2_util::declare_parameter_if_not_declared(
    node, name + ".latch_xy_tolerance", rclcpp::ParameterValue(0.10));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".latch_yaw_tolerance", rclcpp::ParameterValue(0.0873));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".latch_max_remaining", rclcpp::ParameterValue(0.35));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".latch_timeout", rclcpp::ParameterValue(30.0));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".reenter_tolerance", rclcpp::ParameterValue(0.05));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".backup_speed", rclcpp::ParameterValue(0.08));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".latch_rotate_speed", rclcpp::ParameterValue(0.50));
  nav2_util::declare_parameter_if_not_declared(
    node, name + ".latch_max_angular_accel", rclcpp::ParameterValue(1.5));

  node->get_parameter(name + ".latch_xy_tolerance", latch_xy_tol_);
  node->get_parameter(name + ".latch_yaw_tolerance", latch_yaw_tol_);
  node->get_parameter(name + ".latch_max_remaining", latch_max_remaining_);
  node->get_parameter(name + ".latch_timeout", latch_timeout_);
  node->get_parameter(name + ".reenter_tolerance", reenter_tol_);
  node->get_parameter(name + ".backup_speed", backup_speed_);
  node->get_parameter(name + ".latch_rotate_speed", rotate_speed_);
  node->get_parameter(name + ".latch_max_angular_accel", max_angular_accel_);

  // 生命周期发布器：在 activate() 里显式 on_activate 后才真正发消息
  event_pub_ = node->create_publisher<std_msgs::msg::String>(
    "/latched_shim/events", rclcpp::QoS(10));

  shim_ = std::make_unique<nav2_rotation_shim_controller::RotationShimController>();
  shim_->configure(parent, name, tf, costmap_ros);

  RCLCPP_INFO(
    logger_, "LatchedGoalShim 已加载：xy %.2f m / yaw %.4f rad，闩锁超时 %.0f s，"
    "倒退速度 %.2f m/s", latch_xy_tol_, latch_yaw_tol_, latch_timeout_, backup_speed_);
}

void LatchedGoalShim::cleanup()
{
  if (shim_) {
    shim_->cleanup();
  }
}

void LatchedGoalShim::activate()
{
  if (shim_) {
    shim_->activate();
  }
  if (event_pub_) {
    event_pub_->on_activate();
  }
}

void LatchedGoalShim::deactivate()
{
  if (event_pub_) {
    event_pub_->on_deactivate();
  }
  if (shim_) {
    shim_->deactivate();
  }
}

void LatchedGoalShim::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  if (shim_) {
    shim_->setSpeedLimit(speed_limit, percentage);
  }
}

void LatchedGoalShim::setPlan(const nav_msgs::msg::Path & path)
{
  if (!path.poses.empty()) {
    const auto & p = path.poses.back().pose.position;
    const bool new_goal = !has_goal_ ||
      std::hypot(p.x - goal_.pose.position.x, p.y - goal_.pose.position.y) > 1e-3;
    if (new_goal && has_goal_) {
      RCLCPP_INFO(
        logger_, "目标更新，重置闩锁：旧(%.3f,%.3f) 新(%.3f,%.3f)",
        goal_.pose.position.x, goal_.pose.position.y, p.x, p.y);
    }
    goal_ = path.poses.back();
    has_goal_ = true;
    if (new_goal) {
      resetLatch();
    }
  }
  path_ = path;
  if (shim_) {
    shim_->setPlan(path);
  }
}

void LatchedGoalShim::resetLatch()
{
  latched_ = false;
  phase_ = Phase::NONE;
  aligned_reported_ = false;
}

double LatchedGoalShim::remainingPathLength(const geometry_msgs::msg::PoseStamped & pose) const
{
  if (path_.poses.size() < 2) {
    return 0.0;
  }
  size_t best = 0;
  double best_d = std::numeric_limits<double>::max();
  for (size_t i = 0; i < path_.poses.size(); ++i) {
    const auto & p = path_.poses[i].pose.position;
    const double d = std::hypot(
      p.x - pose.pose.position.x, p.y - pose.pose.position.y);
    if (d < best_d) {
      best_d = d;
      best = i;
    }
  }
  double len = 0.0;
  for (size_t i = best; i + 1 < path_.poses.size(); ++i) {
    const auto & a = path_.poses[i].pose.position;
    const auto & b = path_.poses[i + 1].pose.position;
    len += std::hypot(b.x - a.x, b.y - a.y);
  }
  return len;
}

double LatchedGoalShim::dtSinceLastCmd()
{
  if (!has_last_cmd_) {
    return 0.05;
  }
  double dt = (clock_->now() - last_cmd_time_).seconds();
  if (dt <= 0.0 || dt > 0.5) {
    dt = 0.05;
  }
  return dt;
}

geometry_msgs::msg::TwistStamped LatchedGoalShim::makeCmd(
  const double & v_in, const double & w_in,
  const geometry_msgs::msg::PoseStamped & pose)
{
  const double dt = dtSinceLastCmd();
  const double max_dv = 1.0 * dt;          // 与 acc_lim_x 对齐
  const double max_dw = max_angular_accel_ * dt;
  const double v = last_v_ + std::clamp(v_in - last_v_, -max_dv, max_dv);
  const double w = last_w_ + std::clamp(w_in - last_w_, -max_dw, max_dw);
  last_v_ = v;
  last_w_ = w;
  has_last_cmd_ = true;
  last_cmd_time_ = clock_->now();

  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.stamp = clock_->now();
  cmd.header.frame_id = pose.header.frame_id;
  cmd.twist.linear.x = v;
  cmd.twist.angular.z = w;
  return cmd;
}

geometry_msgs::msg::TwistStamped LatchedGoalShim::rotateCmd(
  const double & yaw_err, const geometry_msgs::msg::PoseStamped & pose)
{
  const double mag = std::min(rotate_speed_, std::max(0.15, 3.0 * std::fabs(yaw_err)));
  return makeCmd(0.0, std::copysign(mag, yaw_err), pose);
}

geometry_msgs::msg::TwistStamped LatchedGoalShim::backupCmd(
  const double & dist, const double & bearing,
  const geometry_msgs::msg::PoseStamped & pose)
{
  const double yaw = tf2::getYaw(pose.pose.orientation);
  // 让终点落在车尾方向：期望航向 = 指向终点的方位 + pi
  const double desired = bearing + M_PI;
  const double err_h = angles::shortest_angular_distance(yaw, desired);
  const double mag = std::min(0.5, std::max(0.15, 2.0 * std::fabs(err_h)));
  double v = 0.0;
  if (std::fabs(err_h) < 0.6) {
    const double speed = std::min(
      backup_speed_, 2.0 * std::max(dist - reenter_tol_, 0.0) + 0.03);
    v = -speed;
  }
  return makeCmd(v, std::copysign(mag, err_h), pose);
}

void LatchedGoalShim::publishEvent(const std::string & text)
{
  if (!event_pub_) {
    return;
  }
  std_msgs::msg::String msg;
  msg.data = text;
  event_pub_->publish(msg);
  RCLCPP_INFO(logger_, "%s", text.c_str());
}

geometry_msgs::msg::TwistStamped LatchedGoalShim::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  if (!shim_) {
    throw std::runtime_error("LatchedGoalShim: 内嵌 controller 未初始化");
  }
  if (!has_goal_ || path_.poses.empty()) {
    return shim_->computeVelocityCommands(pose, velocity, goal_checker);
  }

  // 控制器拿到的 pose 在局部代价地图帧（odom），全局路径在 map 帧；统一到路径帧再算
  geometry_msgs::msg::PoseStamped p = pose;
  if (!goal_.header.frame_id.empty() &&
    p.header.frame_id != goal_.header.frame_id)
  {
    try {
      const auto t = tf_->lookupTransform(
        goal_.header.frame_id, p.header.frame_id, tf2::TimePointZero,
        tf2::durationFromSec(0.15));
      tf2::doTransform(p, p, t);
    } catch (const tf2::TransformException & ex) {
      return shim_->computeVelocityCommands(pose, velocity, goal_checker);
    }
  }

  const auto & gp = goal_.pose.position;
  const double dx = gp.x - p.pose.position.x;
  const double dy = gp.y - p.pose.position.y;
  const double dist = std::hypot(dx, dy);
  const double yaw = tf2::getYaw(p.pose.orientation);
  const double goal_yaw = tf2::getYaw(goal_.pose.orientation);
  const double yaw_err = angles::shortest_angular_distance(yaw, goal_yaw);
  const double remaining = remainingPathLength(p);

  // 跨轮/跨目标保护：闩锁只在终点附近有意义，离终点很远说明是新一段导航
  if (latched_ && dist > 0.5) {
    std::ostringstream ss;
    ss.setf(std::ios::fixed);
    ss.precision(3);
    ss << "LATCH_RESET_FAR dist=" << dist;
    publishEvent(ss.str());
    resetLatch();
  }

  if (!latched_) {
    if (dist <= latch_xy_tol_ && std::fabs(yaw_err) > latch_yaw_tol_ &&
      remaining <= latch_max_remaining_)
    {
      latched_ = true;
      phase_ = Phase::ROTATE;
      latch_start_ = clock_->now();
      aligned_reported_ = false;
      last_v_ = velocity.linear.x;
      last_w_ = velocity.angular.z;
      has_last_cmd_ = false;
      std::ostringstream ss;
      ss.setf(std::ios::fixed);
      ss.precision(3);
      ss << "LATCH_START dist=" << dist << " yaw_err=" << yaw_err
         << " remaining=" << remaining;
      publishEvent(ss.str());
    } else {
      return shim_->computeVelocityCommands(pose, velocity, goal_checker);
    }
  }

  // 已闩锁：先判完成
  if (dist <= latch_xy_tol_ && std::fabs(yaw_err) <= latch_yaw_tol_) {
    if (!aligned_reported_) {
      std::ostringstream ss;
      ss.setf(std::ios::fixed);
      ss.precision(3);
      ss << "LATCH_ALIGNED dist=" << dist << " yaw_err=" << yaw_err;
      publishEvent(ss.str());
      aligned_reported_ = true;
    }
    return makeCmd(0.0, 0.0, pose);
  }

  if ((clock_->now() - latch_start_).seconds() > latch_timeout_) {
    std::ostringstream ss;
    ss.setf(std::ios::fixed);
    ss.precision(3);
    ss << "LATCH_TIMEOUT dist=" << dist << " yaw_err=" << yaw_err;
    publishEvent(ss.str());
    resetLatch();
    return shim_->computeVelocityCommands(pose, velocity, goal_checker);
  }

  if (phase_ == Phase::BACKUP) {
    if (dist <= reenter_tol_) {
      phase_ = Phase::ROTATE;
      std::ostringstream ss;
      ss.setf(std::ios::fixed);
      ss.precision(3);
      ss << "LATCH_REENTER dist=" << dist;
      publishEvent(ss.str());
    }
  } else if (dist > latch_xy_tol_ + 0.005) {
    phase_ = Phase::BACKUP;
    backup_start_dist_ = dist;
    std::ostringstream ss;
    ss.setf(std::ios::fixed);
    ss.precision(3);
    ss << "LATCH_BACKUP dist=" << dist;
    publishEvent(ss.str());
  }

  if (phase_ == Phase::BACKUP) {
    // 倒退必须让距离变小；一旦越退越远就放弃闩锁，交回原控制器
    if (dist > backup_start_dist_ + 0.03) {
      std::ostringstream ss;
      ss.setf(std::ios::fixed);
      ss.precision(3);
      ss << "LATCH_BACKUP_ABORT dist=" << dist
         << " start=" << backup_start_dist_;
      publishEvent(ss.str());
      resetLatch();
      return shim_->computeVelocityCommands(pose, velocity, goal_checker);
    }
    return backupCmd(dist, std::atan2(dy, dx), p);
  }
  return rotateCmd(yaw_err, p);
}

}  // namespace latched_goal_shim

PLUGINLIB_EXPORT_CLASS(latched_goal_shim::LatchedGoalShim, nav2_core::Controller)
