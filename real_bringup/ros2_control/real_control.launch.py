#!/usr/bin/env python3
"""实车底盘控制入口：robot_state_publisher + controller_manager + 两个控制器。

链路：
    /cmd_vel --(diff_drive_controller)--> 硬件接口 DiffBotSerialSystem --(串口)--> STM32
    编码器 --(硬件接口)--> joint_state_broadcaster --> /joint_states
    diff_drive_controller --> /wheel/odom --> robot_localization EKF
    EKF --> odom -> base_footprint（本 launch 不发布该 TF）

前提：
    1. URDF 已打补丁 ros2_control/urdf_real_ros2_control.patch，
       即 use_gazebo:=false 时存在 <ros2_control> 硬件块；
    2. diffbot_control 已 colcon build（插件 diffbot_control/DiffBotSerialSystem 可用）；
    3. 串口 udev 固定名 /dev/diffbot 已生效。

⚠️ 当前硬件接口是骨架：read()/write() 返回 ERROR，控制器加载后无法进入 active。
    本 launch 用于把实车 .launch 结构、话题、TF 归属先固化；
    串口协议实现（diffbot_control/src/diffbot_serial_system.cpp）后即可直接使用。

用法：
    ros2 launch real_control.launch.py
    ros2 launch real_control.launch.py urdf:=/path/to/diff_chassis.urdf.xacro
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    here = os.path.dirname(os.path.abspath(__file__))
    chassis_dir = get_package_share_directory("diff_chassis_description")

    urdf = LaunchConfiguration("urdf")
    params_file = LaunchConfiguration("params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")

    robot_description = ParameterValue(
        Command(["xacro ", urdf, " use_gazebo:=false"]),
        value_type=str,
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{
            "robot_description": robot_description,
            "use_sim_time": use_sim_time,
        }],
    )

    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        name="controller_manager",
        output="screen",
        parameters=[
            {"robot_description": robot_description,
             "use_sim_time": use_sim_time},
            params_file,
        ],
        remappings=[
            # 话题归一化：与仿真分支一致，EKF 的输入固定为 /wheel/odom
            ("/diff_drive_controller/odom", "/wheel/odom"),
            ("/diff_drive_controller/cmd_vel_unstamped", "/cmd_vel"),
        ],
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster",
                   "--controller-manager", "/controller_manager",
                   "--controller-manager-timeout", "30"],
        output="screen",
    )

    diff_drive_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_drive_controller",
                   "--controller-manager", "/controller_manager",
                   "--controller-manager-timeout", "30"],
        output="screen",
    )

    # joint_state_broadcaster 起来后再激活 diff_drive_controller，
    # 避免 diff_drive_controller 先激活时拿不到关节状态
    delay_diff_drive = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[diff_drive_controller_spawner],
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "urdf",
            default_value=os.path.join(chassis_dir, "urdf", "diff_chassis.urdf.xacro"),
            description="机器人描述 xacro；默认取仓库安装后的 diff_chassis_description"),
        DeclareLaunchArgument(
            "params_file",
            default_value=os.path.join(here, "real_ros2_control.yaml"),
            description="controller_manager / 控制器参数"),
        DeclareLaunchArgument(
            "use_sim_time", default_value="false",
            description="实车固定 false"),

        robot_state_publisher,
        controller_manager,
        joint_state_broadcaster_spawner,
        delay_diff_drive,
    ])
