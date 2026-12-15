#!/usr/bin/env python3
"""建图入口：bringup（含 EKF）+ slam_toolbox（online async）。

【实车副本】来源：diffbot_bringup/launch/mapping.launch.py。
改动：use_sim/use_sim_time/gui 默认实车取值；slam 参数与 EKF 参数默认指向
params/config 下的实车副本（slam transform_publish_period=0.02、EKF 50 Hz）。

用法:
    ros2 launch mapping.launch.py
    ros2 launch mapping.launch.py slam_params:=/path/to/slam_toolbox.yaml

建图期间 map -> odom 由 slam_toolbox 发布；不要同时启动 AMCL。
保存地图（实车 use_sim_time 必须 false）:
    ros2 run nav2_map_server map_saver_cli -f <前缀>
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
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

    use_sim = LaunchConfiguration("use_sim")
    use_sim_time = LaunchConfiguration("use_sim_time")
    gui = LaunchConfiguration("gui")
    world = LaunchConfiguration("world")
    slam_params = LaunchConfiguration("slam_params")
    use_ros2_control = LaunchConfiguration("use_ros2_control")

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, "launch", "bringup.launch.py")),
        launch_arguments={
            "use_sim": use_sim,
            "use_sim_time": use_sim_time,
            "gui": gui,
            "world": world,
            "use_ros2_control": use_ros2_control,
            "ekf_params": os.path.join(here, "config", "ekf.yaml"),
        }.items(),
    )

    slam_toolbox = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        parameters=[slam_params, {"use_sim_time": use_sim_time}],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim", default_value="false",
            description="true=Gazebo 仿真，false=实车（本副本默认实车）"),
        DeclareLaunchArgument(
            "use_sim_time", default_value="false",
            description="实车 false（本副本默认 false）"),
        DeclareLaunchArgument(
            "gui", default_value="false",
            description="是否启动 Gazebo 客户端"),
        DeclareLaunchArgument(
            "world", default_value="",
            description="Gazebo world 路径"),
        DeclareLaunchArgument(
            "slam_params",
            default_value=os.path.join(here, "config", "slam_toolbox.yaml"),
            description="slam_toolbox 参数文件（实车副本，transform_publish_period=0.02）"),
        DeclareLaunchArgument(
            "use_ros2_control", default_value="true",
            description="true=ros2_control 驱动分支（默认）；false=旧 gazebo_ros_diff_drive 分支"),

        bringup,
        slam_toolbox,
    ])
