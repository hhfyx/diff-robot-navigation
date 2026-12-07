#!/usr/bin/env python3
"""建图入口（Cartographer 2D）：bringup（含 EKF）+ cartographer_node + 占据栅格节点。

与 mapping.launch.py（slam_toolbox 分支）并存，互不影响：
    - mapping.launch.py                 -> slam_toolbox（旧基线，保留）
    - mapping_cartographer.launch.py    -> Cartographer（任务书新主线）

用法（headless）:
    ros2 launch diffbot_bringup mapping_cartographer.launch.py \
        use_sim:=true gui:=false world:=/path/to/acceptance_15x12.world

建图期间 map -> odom 由 Cartographer 独占发布（EKF 独占 odom -> base_footprint）。
保存地图:
    ros2 run nav2_map_server map_saver_cli -f <前缀> --ros-args -p use_sim_time:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_dir = get_package_share_directory("diffbot_bringup")

    use_sim = LaunchConfiguration("use_sim")
    use_sim_time = LaunchConfiguration("use_sim_time")
    gui = LaunchConfiguration("gui")
    world = LaunchConfiguration("world")
    use_ros2_control = LaunchConfiguration("use_ros2_control")
    config_dir = LaunchConfiguration("cartographer_config_dir")
    config_basename = LaunchConfiguration("cartographer_config_basename")
    resolution = LaunchConfiguration("resolution")
    publish_period_sec = LaunchConfiguration("publish_period_sec")

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, "launch", "bringup.launch.py")),
        launch_arguments={
            "use_sim": use_sim,
            "use_sim_time": use_sim_time,
            "gui": gui,
            "world": world,
            "use_ros2_control": use_ros2_control,
        }.items(),
    )

    cartographer_node = Node(
        package="cartographer_ros",
        executable="cartographer_node",
        name="cartographer_node",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time}],
        arguments=[
            "-configuration_directory", config_dir,
            "-configuration_basename", config_basename,
        ],
        # 与 slam_toolbox 基线同口径：都吃 EKF 的 /odometry/filtered
        remappings=[("odom", "/odometry/filtered")],
    )

    # ROS 2 的 Cartographer 需要独立节点把 submap 拼成 /map（OccupancyGrid）
    occupancy_grid_node = Node(
        package="cartographer_ros",
        executable="cartographer_occupancy_grid_node",
        name="cartographer_occupancy_grid_node",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "resolution": resolution,
            "publish_period_sec": publish_period_sec,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim", default_value="true",
            description="true=Gazebo 仿真，false=实车"),
        DeclareLaunchArgument(
            "use_sim_time", default_value="true",
            description="使用仿真时间（实车请设 false）"),
        DeclareLaunchArgument(
            "gui", default_value="true",
            description="是否启动 Gazebo 客户端"),
        DeclareLaunchArgument(
            "world", default_value="",
            description="Gazebo world 路径"),
        DeclareLaunchArgument(
            "use_ros2_control", default_value="true",
            description="true=ros2_control 驱动分支（默认）；false=旧 gazebo_ros_diff_drive 分支"),
        DeclareLaunchArgument(
            "cartographer_config_dir",
            default_value=os.path.join(bringup_dir, "config"),
            description="Cartographer lua 配置目录"),
        DeclareLaunchArgument(
            "cartographer_config_basename", default_value="cartographer_2d.lua",
            description="Cartographer lua 文件名"),
        DeclareLaunchArgument(
            "resolution", default_value="0.05",
            description="/map 分辨率（m/格），与 slam_toolbox 基线一致"),
        DeclareLaunchArgument(
            "publish_period_sec", default_value="1.0",
            description="/map 发布周期（s）"),

        bringup,
        cartographer_node,
        occupancy_grid_node,
    ])
