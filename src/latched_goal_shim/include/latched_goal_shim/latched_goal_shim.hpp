#ifndef LATCHED_GOAL_SHIM__LATCHED_GOAL_SHIM_HPP_
#define LATCHED_GOAL_SHIM__LATCHED_GOAL_SHIM_HPP_

#include <memory>
#include <string>

#include "nav2_core/controller.hpp"
#include "nav2_rotation_shim_controller/nav2_rotation_shim_controller.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "std_msgs/msg/string.hpp"

namespace latched_goal_shim
{

/**
 * @class latched_goal_shim::LatchedGoalShim
 * @brief 在内嵌 RotationShimController 之外加一层"终点朝向闩锁"。
 *
 * 动机（2026-12-14 静态轮诊断）：shim 的 rotate_to_goal_heading 只在
 * position_goal_checker（xy 0.10 m）内生效，旋转过程中估计位置漂出 1~2 cm
 * 就关闭分支，车停在路径朝向（≈50°）而不是终点朝向，且 DWB 无
 * RotateToGoal、不能倒车，再没人把朝向补回去。
 *
 * 本层行为：
 *  1) 距终点 <= latch_xy_tolerance 且 |朝向差| > latch_yaw_tolerance 时置闩锁；
 *  2) 闩锁后即使估计位置漂出容差也不退出，持续原地转到终点朝向；
 *  3) 漂出容差（> latch_xy_tolerance + 5 mm）时进入反向恢复：把终点放到车尾
 *     方向，低速倒退回流差内（<= reenter_tolerance），再回到转向；
 *  4) 闩锁超时（默认 30 s）或到达终点后释放，回到 shim 原行为；
 *  5) 只在剩余路径长度 <= latch_max_remaining 时闩锁，避免中途经过终点附近
 *     （例如重规划路过）被误触发。
 *
 * 成功判据与 goal_checker 完全沿用外部（xy 0.10 m / yaw 0.0873 rad），本层不参与判定。
 */
class LatchedGoalShim : public nav2_core::Controller
{
public:
  LatchedGoalShim() = default;
  ~LatchedGoalShim() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  void setPlan(const nav_msgs::msg::Path & path) override;

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

private:
  enum class Phase {NONE, ROTATE, BACKUP};

  double remainingPathLength(const geometry_msgs::msg::PoseStamped & pose) const;
  geometry_msgs::msg::TwistStamped rotateCmd(
    const double & yaw_err, const geometry_msgs::msg::PoseStamped & pose);
  geometry_msgs::msg::TwistStamped backupCmd(
    const double & dist, const double & bearing,
    const geometry_msgs::msg::PoseStamped & pose);
  geometry_msgs::msg::TwistStamped makeCmd(
    const double & v, const double & w, const geometry_msgs::msg::PoseStamped & pose);
  void publishEvent(const std::string & text);
  void resetLatch();
  double dtSinceLastCmd();

  std::unique_ptr<nav2_rotation_shim_controller::RotationShimController> shim_;

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  rclcpp::Logger logger_{rclcpp::get_logger("LatchedGoalShim")};
  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::String>::SharedPtr event_pub_;

  nav_msgs::msg::Path path_;
  geometry_msgs::msg::PoseStamped goal_;
  bool has_goal_{false};

  bool latched_{false};
  Phase phase_{Phase::NONE};
  rclcpp::Time latch_start_;
  bool aligned_reported_{false};
  double backup_start_dist_{0.0};

  double latch_xy_tol_{0.10};
  double latch_yaw_tol_{0.0873};
  double latch_max_remaining_{0.35};
  double latch_timeout_{30.0};
  double reenter_tol_{0.05};
  double backup_speed_{0.08};
  double rotate_speed_{0.50};
  double max_angular_accel_{1.5};

  double last_v_{0.0};
  double last_w_{0.0};
  rclcpp::Time last_cmd_time_;
  bool has_last_cmd_{false};
};

}  // namespace latched_goal_shim

#endif  // LATCHED_GOAL_SHIM__LATCHED_GOAL_SHIM_HPP_
