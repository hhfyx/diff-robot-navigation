// B 样条路径平滑的 nav2_core::Smoother 实现（实验叠加层）。
//
// 输入是行为树 SmoothPath 动作送来的全局栅格路径；输出是三次 B 样条平滑后的
// 稠密路径。预处理与仓库 diffbot_pathtrack 一致：先做膨胀代价地图上的视线捷径
// 取角点并合并碎段，再按固定间距加密控制点做拟合；候选正则强度里取
// "无碰撞 ∧ 曲率 ≤ max_curvature ∧ 偏离 ≤ max_deviation" 且最大曲率最小者。
// 全部候选都不可行时保留原路径（记录告警），保证行为树不因平滑失败而中断。

#ifndef PATHTRACK_NAV2__BSPLINE_SMOOTHER_HPP_
#define PATHTRACK_NAV2__BSPLINE_SMOOTHER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "nav2_core/smoother.hpp"
#include "nav2_costmap_2d/costmap_subscriber.hpp"
#include "nav2_costmap_2d/footprint_subscriber.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2_ros/buffer.h"

#include "pathtrack_nav2/bspline_fit.hpp"

namespace pathtrack_nav2
{

class BSplineSmoother : public nav2_core::Smoother
{
public:
  BSplineSmoother() = default;
  ~BSplineSmoother() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_sub,
    std::shared_ptr<nav2_costmap_2d::FootprintSubscriber> footprint_sub) override;

  void cleanup() override;
  void activate() override {}
  void deactivate() override {}

  bool smooth(
    nav_msgs::msg::Path & path,
    const rclcpp::Duration & max_time) override;

private:
  struct Candidate
  {
    Polyline curve;
    double lambda{0.0};
    double max_curvature{0.0};
    double deviation{0.0};
    double length{0.0};
    bool collision_free{true};
  };

  Polyline shortcut(
    const Polyline & pts,
    const nav2_costmap_2d::Costmap2D * costmap) const;

  bool isFree(
    double x, double y,
    const nav2_costmap_2d::Costmap2D * costmap) const;

  bool segmentFree(
    const Pt2 & a, const Pt2 & b, double step,
    const nav2_costmap_2d::Costmap2D * costmap) const;

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  rclcpp::Logger logger_{rclcpp::get_logger("pathtrack_nav2")};
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;

  // 约束参数（默认值与 diffbot_pathtrack/config/pathtrack.yaml 一致）
  double max_curvature_{4.0};
  double max_deviation_{0.08};
  double dense_step_{0.01};
  double min_node_spacing_{0.50};
  double control_step_{0.40};
  double endpoint_weight_{30.0};
  double visible_step_{0.01};
  int blocked_cost_{253};
  double min_length_{0.50};
  std::vector<double> lambda_candidates_{
    0.0, 1.0e-6, 1.0e-5, 1.0e-4, 3.0e-4, 1.0e-3, 3.0e-3, 1.0e-2};
};

}  // namespace pathtrack_nav2

#endif  // PATHTRACK_NAV2__BSPLINE_SMOOTHER_HPP_
