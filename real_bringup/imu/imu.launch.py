#!/usr/bin/env python3
"""H30 mini IMU 启动入口（配合 imu_driver.py）。

用法：
    ros2 launch imu.launch.py
    ros2 launch imu.launch.py port:=/dev/ttyUSB1 baudrate:=115200
    ros2 launch imu.launch.py protocol:=synthetic      # 无硬件自检

注意：
    * 设备名用 udev 固定名 /dev/imu，见 udev/99-imu.rules；
    * frame_id 必须是 imu_link，与 URDF 中 imu_joint 的 child 一致；
    * 实车 use_sim_time 必须 false，否则节点时间戳会停在 0。
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    here = os.path.dirname(os.path.abspath(__file__))
    driver = os.path.join(here, "imu_driver.py")

    port = LaunchConfiguration("port")
    baudrate = LaunchConfiguration("baudrate")
    protocol = LaunchConfiguration("protocol")
    frame_id = LaunchConfiguration("frame_id")
    publish_rate = LaunchConfiguration("publish_rate")
    use_sim_time = LaunchConfiguration("use_sim_time")

    return LaunchDescription([
        DeclareLaunchArgument(
            "port", default_value="/dev/imu",
            description="IMU 串口；实车用 udev 固定名 /dev/imu"),
        DeclareLaunchArgument(
            "baudrate", default_value="115200",
            description="波特率必须按 H30 mini 厂家手册确认（候选 115200/460800/921600）"),
        DeclareLaunchArgument(
            "protocol", default_value="wit",
            description="wit=候选协议 A（0x55 帧）；synthetic=无硬件合成数据"),
        DeclareLaunchArgument(
            "frame_id", default_value="imu_link",
            description="必须与 URDF 的 imu_link 一致"),
        DeclareLaunchArgument(
            "publish_rate", default_value="100.0",
            description="发布频率，规格书要求 100–200 Hz"),
        DeclareLaunchArgument(
            "use_sim_time", default_value="false",
            description="实车 false"),

        Node(
            executable=driver,
            name="imu_driver",
            output="screen",
            parameters=[{
                "port": port,
                "baudrate": baudrate,
                "protocol": protocol,
                "frame_id": frame_id,
                "publish_rate": publish_rate,
                "use_sim_time": use_sim_time,
            }],
        ),
    ])
