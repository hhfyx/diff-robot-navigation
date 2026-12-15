#!/usr/bin/env python3
"""RPLIDAR A2 专用启动入口（sllidar_ros2，实车用）。

与上游 launch/sllidar_a2m8_launch.py 的差异：
  1. 默认串口改成 udev 固定名 /dev/rplidar，而不是 /dev/ttyUSB0，
     避免插拔顺序变化后雷达和底盘串口互换；
  2. 默认 frame_id 改成 lidar_link，与 diff_chassis.urdf.xacro 中的连杆一致，
     否则 TF 里找不到 laser，扫描点会被丢弃；
  3. 话题显式 remap 到 /scan，与规格书 4.3 话题清单一致；
  4. 上游 launch 声明了 scan_mode 却没有传给节点，这里补上（A2M8 用 Sensitivity）。

A2 关键参数（来自 Slamtec 手册与上游 launch 默认值，上实车后需复核）：
  串口 115200 8N1；扫描频率 10 Hz；量程 0.15–12 m；
  scan_mode=Sensitivity（A2M8 的典型模式，Mode 可选 Sensitivity / Express）。

用法：
    ros2 launch sllidar_a2.launch.py
    ros2 launch sllidar_a2.launch.py serial_port:=/dev/ttyUSB0
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    serial_port = LaunchConfiguration("serial_port")
    serial_baudrate = LaunchConfiguration("serial_baudrate")
    frame_id = LaunchConfiguration("frame_id")
    scan_mode = LaunchConfiguration("scan_mode")
    angle_compensate = LaunchConfiguration("angle_compensate")
    inverted = LaunchConfiguration("inverted")

    lidar_node = Node(
        package="sllidar_ros2",
        executable="sllidar_node",
        name="sllidar_node",
        output="screen",
        parameters=[{
            "channel_type": "serial",
            "serial_port": serial_port,
            "serial_baudrate": serial_baudrate,
            "frame_id": frame_id,
            "inverted": inverted,
            "angle_compensate": angle_compensate,
            "scan_mode": scan_mode,
            "use_sim_time": use_sim_time,
        }],
        # 驱动内部发布 "scan"，统一到全栈约定的 /scan
        remappings=[("scan", "/scan")],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "serial_port", default_value="/dev/rplidar",
            description="雷达串口；实车用 udev 固定名 /dev/rplidar"),
        DeclareLaunchArgument(
            "serial_baudrate", default_value="115200",
            description="RPLIDAR A2 固定 115200"),
        DeclareLaunchArgument(
            "frame_id", default_value="lidar_link",
            description="必须与 URDF 中的雷达连杆名一致"),
        DeclareLaunchArgument(
            "scan_mode", default_value="Sensitivity",
            description="A2M8 用 Sensitivity；实测可改 Express"),
        DeclareLaunchArgument(
            "angle_compensate", default_value="true",
            description="角度补偿，A2 输出不均匀时必须开"),
        DeclareLaunchArgument(
            "inverted", default_value="false",
            description="雷达倒装时才设 true"),
        DeclareLaunchArgument(
            "use_sim_time", default_value="false",
            description="实车 false；只在回放 bag 时设 true"),
        lidar_node,
    ])
