// 自适应前视纯跟踪的 nav2_core::Controller 实现（实验叠加层）。
//
// 控制律与仓库 diffbot_pathtrack/diffbot_pathtrack/pure_pursuit.py 同源：
//   alpha  = atan2(y_t - y, x_t - x) - theta
//   kappa  = 2 sin(alpha) / Ld
//   omega  = v * kappa
//   Ld     = clip(base + gain * v, Ld_min, Ld_max) / (1 + k_curv * |kappa_ref|)
// 速度同时受巡航上限、弯道横向加速度上限与终点制动曲线约束；终点段原地
// 对齐路径末端朝向（末端位姿朝向 = 目标朝向），以便外部 goal checker 收尾。
//
// 与离线 Python 版的不同点（闭环必须）：不模拟执行器一阶滞后与积分，
// 由 Gazebo + velocity_smoother 提供真实响应；增加 carrot 处代价地图碰撞收缩。

#ifndef PATHTRACK_NAV2__PURE_PURSUIT_CONTROLLER_HPP_
#define PATHTRACK_NAV2__PURE_PURSUIT_CONTROLLER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "tf2_ros/buffer.h"

#include "pathtrack_nav2/bspline_fit.hpp"

namespace pathtrack_nav2
{

class PurePursuitController : public nav2_core::Controller
{
public:
  PurePursuitController() = default;
  ~PurePursuitController() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  void setPlan(const nav_msgs::msg::Path & path) override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

private:
  size_t nearestIndex(double x, double y, size_t hint) const;
  unsigned char costAt(double x, double y) const;
  void publishActivePath(const nav_msgs::msg::Path & path);
  geometry_msgs::msg::TwistStamped zeroTwist();

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  rclcpp::Logger logger_{rclcpp::get_logger("pathtrack_nav2")};
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr active_path_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr telemetry_pub_;

  // 跟踪用（代价地图坐标系）与对外发布用（原始 map 系）的两份路径
  Polyline xy_;
  std::vector<double> s_;
  std::vector<double> heading_;
  std::vector<double> kappa_;
  nav_msgs::msg::Path path_map_;
  geometry_msgs::msg::Pose goal_pose_;
  bool has_plan_{false};
  size_t idx_{0};

  // 参数（默认值与 diffbot_pathtrack/config/pathtrack.yaml 一致）
  double desired_linear_vel_{0.25};
  double lookahead_base_{0.30};
  double lookahead_gain_{1.20};
  double lookahead_min_{0.30};
  double lookahead_max_{0.90};
  double curvature_gain_{0.60};
  double max_curvature_{4.0};
  double max_lateral_accel_{0.60};
  double max_yaw_rate_{1.20};
  double max_accel_{0.40};
  double max_decel_{0.50};
  double control_period_{0.05};
  double rotate_to_heading_min_angle_{0.785};
  double rotate_to_heading_angular_vel_{0.50};
  double goal_align_dist_{0.06};
  double goal_align_yaw_tol_{0.0436};
  double goal_align_angular_vel_{0.35};
  double slow_down_distance_{0.25};
  double min_speed_{0.04};
  int blocked_cost_{253};
  double speed_limit_ratio_{1.0};
  // 原地转向方向锁定：|e_th|≈π 时 wrap 每周期翻符号会让机器人左右摇摆，
  // 锁定一次方向直到航向偏差明显减小
  int turn_sign_{0};
};

}  // namespace pathtrack_nav2

#endif  // PATHTRACK_NAV2__PURE_PURSUIT_CONTROLLER_HPP_
