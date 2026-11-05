#!/usr/bin/env python

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('op3_webots_ros2')
    op3_manager_dir = get_package_share_directory('op3_manager')
    world = LaunchConfiguration('world')

    # Webots + webots_ros2 driver + ros2_control (proven-working stack)
    webots_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_dir, 'launch', 'op3_launch.py')
        ),
        launch_arguments={'world': world}.items(),
    )

    # Bridge: op3_manager simulation topics <-> ros2_control trajectory controller
    bridge = Node(
        package='op3_webots_ros2',
        executable='op3_webots_bridge.py',
        output='screen',
        parameters=[{
            'mapping_file': os.path.join(pkg_dir, 'config', 'joint_mapping.yaml'),
        }],
    )

    # op3_manager in simulation mode (gazebo-style topic interface)
    op3_manager = Node(
        package='op3_manager',
        executable='op3_manager',
        output='screen',
        parameters=[{
            'simulation': True,
            'simulation_robot_name': 'robotis_op3',
            'offset_file_path': os.path.join(op3_manager_dir, 'config', 'offset.yaml'),
            'robot_file_path': os.path.join(op3_manager_dir, 'config', 'OP3.robot'),
            'init_file_path': os.path.join(op3_manager_dir, 'config', 'dxl_init_OP3.yaml'),
            'device_name': '/dev/ttyUSB0',
        }],
    )

    # Delay op3_manager until Webots + controllers are up
    delayed_op3_manager = TimerAction(
        period=10.0,
        actions=[op3_manager],
    )

    # Webots Camera (raw Image) -> CompressedImage (ball_detector hanya terima CompressedImage)
    image_republish = Node(
        package='image_transport',
        executable='republish',
        arguments=['raw', 'in', 'compressed', 'out'],
        remappings=[
            ('in', '/usb_cam_node/image_raw'),
            ('out', '/usb_cam_node/image_raw'),
        ],
        output='screen',
    )

    # Ball detector dengan input dari kamera Webots (topik sama dengan real bringup)
    ball_detector_params = os.path.join(pkg_dir, 'config', 'ball_detector_sim.yaml')
    ball_detector = Node(
        package='op3_ball_detector',
        namespace='ball_detector_node',
        executable='ball_detector_node',
        remappings=[
            ('/ball_detector_node/image_in', '/usb_cam_node/image_raw/compressed'),
            ('/ball_detector_node/cameraInfo_in', '/usb_cam_node/camera_info'),
        ],
        parameters=[
            {'yaml_path': ball_detector_params},
            ball_detector_params,
        ],
        output='screen',
    )

    # IMU bridge: /webots/imu -> /robotis/open_cr/imu + /robotis/open_cr/yaw
    imu_bridge = Node(
        package='op3_webots_ros2',
        executable='imu_bridge.py',
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value='op3_robocup.wbt',
            description='World file from op3_webots_ros2/worlds'
        ),
        webots_stack,
        bridge,
        delayed_op3_manager,
        image_republish,
        ball_detector,
        imu_bridge,
    ])
