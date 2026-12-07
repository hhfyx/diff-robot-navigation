-- Cartographer 2D 在线建图参数（替换 slam_toolbox 主线，2026-12 任务书要求）
--
-- 与现有 TF 链的衔接（规格书 4.4 节铁律，不能有两个发布源）：
--   EKF           发布 odom -> base_footprint
--   Cartographer  只发布 map -> odom（published_frame=odom、provide_odom_frame=false）
-- 因此这里 tracking_frame 取 base_footprint，published_frame 取 odom。
--
-- 输入：/scan（10 Hz、720 线、量程 0.15–12 m、高斯噪声 15 mm）
--       /odometry/filtered（EKF 输出，10 Hz；launch 里把 odom remap 到该话题）
-- 为什么接 EKF 里程计：slam_toolbox 基线本身就用 odom->base_footprint 作为
-- 扫描匹配先验，Cartographer 也接同一路 EKF 输出才算同口径；只用常速度外推
-- 在长走廊/转弯处先验更差。仿真 EKF 有约 6.4 mm/s 静止漂移，但扫描匹配与
-- 位姿图会约束它，且该漂移在两条链路里同样存在。

include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,

  map_frame = "map",
  tracking_frame = "base_footprint",
  published_frame = "odom",
  odom_frame = "odom",
  provide_odom_frame = false,
  publish_frame_projected_to_2d = true,
  use_pose_extrapolator = true,

  use_odometry = true,
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  -- 10 Hz 单回波雷达：一帧一次插入，不再细分
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,

  lookup_transform_timeout_sec = 0.2,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 5e-3,
  trajectory_publish_period_sec = 30e-3,

  rangefinder_sampling_ratio = 1.,
  odometry_sampling_ratio = 1.,
  fixed_frame_pose_sampling_ratio = 1.,
  imu_sampling_ratio = 1.,
  landmarks_sampling_ratio = 1.,
}

MAP_BUILDER.use_trajectory_builder_2d = true

-- 与 A2 雷达实测特性对齐
TRAJECTORY_BUILDER_2D.min_range = 0.15
TRAJECTORY_BUILDER_2D.max_range = 12.0
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 5.0

-- 2D 建图不依赖 IMU；IMU 只用于 EKF，避免两处各自积分
TRAJECTORY_BUILDER_2D.use_imu_data = false

-- 每累积 1 帧做一个节点；靠 motion filter 控制节点密度
TRAJECTORY_BUILDER_2D.num_accumulated_range_data = 1
-- 与 slam_toolbox 基线 minimum_travel_distance/heading=0.1/0.1 对齐
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.1
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(5.0)
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 1.0

-- 相关扫描匹配：室内弱特征（长走廊）下给位姿外推兜底
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.1
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(20.)
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.translation_delta_cost_weight = 10.
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.rotation_delta_cost_weight = 1e-1

-- Ceres 扫描匹配权重：EKF odom 只作初值/先验，最终仍偏信激光
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 20.
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 40.

-- 子图：0.05 m 与基线一致；90 帧 ≈ 9 s 一个子图
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 90
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.resolution = 0.05

-- 回环
POSE_GRAPH.optimize_every_n_nodes = 90
POSE_GRAPH.constraint_builder.min_score = 0.65
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.70
POSE_GRAPH.constraint_builder.sampling_ratio = 0.3
POSE_GRAPH.optimization_problem.huber_scale = 1e2

return options
