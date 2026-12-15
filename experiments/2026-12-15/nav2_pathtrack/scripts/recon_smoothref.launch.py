#!/usr/bin/env python3
"""离线重建 Nav2 planner_server + smoother_server（无 Gazebo / AMCL）。

用途：为 pp_bspline 组补充「以平滑后路径为基准」的横向/航向误差口径。
原始实验里 /plan 承载的是规划器原始栅格路径（planner_server 发布），
平滑后路径只经行为树黑板送进 FollowPath（控制器再转发到
/pathtrack/active_path），两者都没有落盘，因此用与实验完全相同的
planner / smoother 参数离线重建。

只启动：map_server + planner_server（含 global_costmap）+ smoother_server
        + lifecycle_manager。

用法:
    ros2 launch scripts/recon_smoothref.launch.py \
        params_file:=config/nav2_smoothref_recon.yaml \
        map:=.../acceptance_15x12.yaml
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params_file = LaunchConfiguration("params_file")
    map_yaml = LaunchConfiguration("map")

    remappings = [("/tf", "tf"), ("/tf_static", "tf_static")]

    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[params_file, {"yaml_filename": map_yaml,
                                  "use_sim_time": False}],
        remappings=remappings,
    )

    planner_server = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        output="screen",
        parameters=[params_file, {"use_sim_time": False}],
        remappings=remappings,
    )

    smoother_server = Node(
        package="nav2_smoother",
        executable="smoother_server",
        name="smoother_server",
        output="screen",
        parameters=[params_file, {"use_sim_time": False}],
        remappings=remappings,
    )

    lifecycle_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_recon",
        output="screen",
        parameters=[{"use_sim_time": False,
                     "autostart": True,
                     "bond_timeout": 0.0,
                     "node_names": ["map_server",
                                    "planner_server",
                                    "smoother_server"]}],
    )

    # 离线重建没有 Gazebo/AMCL，补一条静态 map→base_footprint，
    # 让 global_costmap 能查到机器人位姿（全局代价地图非滚动，位置不影响栅格）
    static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="recon_static_tf",
        output="screen",
        arguments=["0", "0", "0", "0", "0", "0", "map", "base_footprint"],
    )

    return LaunchDescription([
        DeclareLaunchArgument("params_file"),
        DeclareLaunchArgument("map"),
        map_server, planner_server, smoother_server, lifecycle_manager,
        static_tf,
    ])
