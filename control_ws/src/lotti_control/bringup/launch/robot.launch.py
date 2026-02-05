# Copyright 2023 ros2_control Development Team
# Copyright 2025 ResQ Bots
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0

import os
import yaml
from launch import LaunchDescription
from launch.actions import RegisterEventHandler, DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution, LaunchConfiguration

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder

def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)
    try:
        with open(absolute_file_path, "r") as file:
            return yaml.safe_load(file)
    except EnvironmentError:
        return None


def generate_launch_description():
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(
            "gui",
            default_value="true",
            description="Start RViz2 automatically with this launch file.",
        )
    )

    # Get URDF via xacro
    robot_description_content = Command([
        PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution([
                FindPackageShare("lotti_control"),
                    "description/urdf",
                    "Lotti.urdf.xacro",
                ]
            ),
        ]
    )

    robot_description = {"robot_description": robot_description_content}

    robot_controllers = PathJoinSubstitution([
        FindPackageShare("lotti_control"), "config", "Lotti_controllers.yaml"]
    )

    rviz_config_file = PathJoinSubstitution([
        FindPackageShare("lotti_control"), "config", "view_lotti.rviz"]
    )

    # === ros2_control stack ===
    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_controllers],
        remappings=[("~/robot_description", "/robot_description"),],
        output="both",
    )

    robot_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[robot_description],
    )

    gui = LaunchConfiguration("gui")
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
        condition=IfCondition(gui),
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["arm_controller", "-c", "/controller_manager"],
    )

    chain_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["chain_controller", "-c", "/controller_manager"],
    )

    flipper_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["flipper_controller", "-c", "/controller_manager"],
    )

    # Delay rviz start after joint_state_broadcaster
    delay_rviz_after_joint_state_broadcaster_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[rviz_node],
        )
    )

    delay_joint_state_broadcaster_after_robot_controller_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=arm_controller_spawner,
            on_exit=[joint_state_broadcaster_spawner],
        )
    )

    delay_chain_controller_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=arm_controller_spawner,
            on_exit=[chain_controller_spawner],
        )
    )

    delay_flipper_controller_spawner = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=chain_controller_spawner,
            on_exit=[flipper_controller_spawner],
        )
    )

    # === MoveIt Servo ===
    servo_yaml = load_yaml("lotti_control", "config/lotti_servo_config.yaml")
    servo_params = {"moveit_servo": servo_yaml}

    moveit_config = (
        MoveItConfigsBuilder("lotti")
        .robot_description(file_path="config/Lotti.urdf.xacro")
        .to_moveit_configs()
    )

    servo_node = Node(
        package="moveit_servo",
        executable="servo_node_main",
        parameters=[
            servo_params,
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
        ],
        output="screen",
    )

    delay_servo_node = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[servo_node],
        )
    )

    # === Teleop ===
    teleop_package = get_package_share_directory('lotti_teleop')
    teleop_node = IncludeLaunchDescription(
        os.path.join(teleop_package, 'launch', 'teleop_launch.py'),
    )

    delay_teleop = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[teleop_node],
        )
    )

    joy_node = Node(
        package='joy',
        executable='joy_node',
    )

    # === Cameras (from original robot.launch.py) ===
    # Front camera
    cam_front = Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        name='cam_front',
        parameters=[{
            'video_device': '/dev/video0',
            'image_width': 640,
            'image_height': 480,
            'framerate': 15.0,
            'pixel_format': 'yuyv2rgb',
        }],
        remappings=[
            ('image_raw', '/cam_front/image_raw'),
        ],
    )

    # Rear camera
    cam_rear = Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        name='cam_rear',
        parameters=[{
            'video_device': '/dev/video2',
            'image_width': 640,
            'image_height': 480,
            'framerate': 15.0,
            'pixel_format': 'yuyv2rgb',
        }],
        remappings=[
            ('image_raw', '/cam_rear/image_raw'),
        ],
    )

    # Web video server for HTTP streaming
    web_video_server = Node(
        package='web_video_server',
        executable='web_video_server',
        name='web_video_server',
    )

    # === All nodes to launch ===
    nodes = [
        controller_manager,
        robot_state_pub_node,
        arm_controller_spawner,
        delay_chain_controller_spawner,
        delay_flipper_controller_spawner,
        delay_rviz_after_joint_state_broadcaster_spawner,
        delay_joint_state_broadcaster_after_robot_controller_spawner,
        delay_servo_node,
        joy_node,
        delay_teleop,
        cam_front,
        cam_rear,
        web_video_server,
    ]

    return LaunchDescription(declared_arguments + nodes)
