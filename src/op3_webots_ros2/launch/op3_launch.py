#!/usr/bin/env python

import os
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch.substitutions.path_join_substitution import PathJoinSubstitution
from launch import LaunchDescription
from launch_ros.actions import Node
import launch
from ament_index_python.packages import get_package_share_directory
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController
from webots_ros2_driver.wait_for_controller_connection import WaitForControllerConnection


def generate_launch_description():
    package_dir = get_package_share_directory('op3_webots_ros2')
    world = LaunchConfiguration('world')
    mode = LaunchConfiguration('mode')
    use_sim_time = LaunchConfiguration('use_sim_time', default=True)

    webots = WebotsLauncher(
        world=PathJoinSubstitution([package_dir, 'worlds', world]),
        mode=mode,
        ros2_supervisor=True,
        # world di-copy ke folder sementara, jadi cari controller project
        # (controllers/field_referee) lewat extra project path
        additional_env={'WEBOTS_EXTRA_PROJECT_PATH': package_dir},
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': '<robot name=""><link name=""/></robot>'
        }],
    )

    controller_manager_timeout = ['--controller-manager-timeout', '50']
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        arguments=['joint_state_broadcaster'] + controller_manager_timeout,
    )
    position_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        output='screen',
        arguments=['position_controller'] + controller_manager_timeout,
    )

    robot_description_path = os.path.join(package_dir, 'urdf', 'op3_webots.urdf')
    ros2_control_params = os.path.join(package_dir, 'config', 'ros2control.yml')

    op3_driver = WebotsController(
        robot_name='OP3',
        parameters=[
            {'robot_description': robot_description_path,
             'use_sim_time': use_sim_time,
             'set_robot_state_publisher': True},
            ros2_control_params
        ],
        respawn=True
    )

    waiting_nodes = WaitForControllerConnection(
        target_driver=op3_driver,
        nodes_to_start=[
            joint_state_broadcaster_spawner,
            position_controller_spawner
        ]
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value='op3_robocup.wbt',
            description='Choose one of the world files from `op3_webots_ros2/worlds` directory'
        ),
        DeclareLaunchArgument(
            'mode',
            default_value='realtime',
            description='Webots startup mode'
        ),
        webots,
        webots._supervisor,

        robot_state_publisher,

        op3_driver,
        waiting_nodes,

        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=webots,
                on_exit=[
                    launch.actions.EmitEvent(event=launch.events.Shutdown())
                ],
            )
        ),
    ])
