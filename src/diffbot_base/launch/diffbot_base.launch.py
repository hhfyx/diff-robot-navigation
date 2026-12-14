#!/usr/bin/env python3
"""启动 diffbot_base 实车串口节点。

用法：
    ros2 launch diffbot_base diffbot_base.launch.py
    ros2 launch diffbot_base diffbot_base.launch.py port:=/dev/ttyUSB0 publish_tf:=true

注意：
    - publish_tf=true 只用于没有 EKF 的首次联调；接 EKF 前必须改回 false。
    - 设备名、轮距、轮半径、CPR 默认从 config/diffbot_base.yaml 读取。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_dir = get_package_share_directory("diffbot_base")
    default_params = os.path.join(pkg_dir, "config", "diffbot_base.yaml")

    params_file = LaunchConfiguration("params_file")
    port = LaunchConfiguration("port")
    publish_tf = LaunchConfiguration("publish_tf")

    return LaunchDescription([
        DeclareLaunchArgument("params_file", default_value=default_params),
        DeclareLaunchArgument("port", default_value="/dev/diffbot"),
        DeclareLaunchArgument("publish_tf", default_value="false"),
        Node(
            package="diffbot_base",
            executable="serial_node",
            name="diffbot_base",
            output="screen",
            parameters=[
                params_file,
                {
                    "port": port,
                    "publish_tf": ParameterValue(publish_tf, value_type=bool),
                },
            ],
        ),
    ])
