#!/usr/bin/env python3
"""
bringup.launch.py

One-command bring-up for the autonomous service robot. Starts the five core
nodes that replace what used to be five manual terminal tabs:

  1. hoverboard_node        - motor driver + odometry  (/odom, TF odom->base_footprint)
  2. sllidar_node           - RPLIDAR A1M8 driver, remapped /scan -> /scan_raw
  3. scan_to_scan_filter_chain - laser_filters, drops returns < 0.40 m,
                              republishes clean /scan
  4. robot_state_publisher  - loads robot.urdf, publishes static TF
  5. joint_state_publisher  - publishes /joint_states

Data flow:
  RPLIDAR -> sllidar_node -> /scan_raw -> filter_chain -> /scan -> (SLAM, Nav2)
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import GroupAction


def generate_launch_description():
    nav2_config_dir = get_package_share_directory('robot_nav2_config')
    description_dir = get_package_share_directory('robot_description')

    urdf_path = os.path.join(description_dir, 'urdf', 'robot.urdf')
    with open(urdf_path, 'r') as f:
        robot_description = f.read()

    laser_filter_config = os.path.join(
        nav2_config_dir, 'config', 'laser_filter.yaml')

    return LaunchDescription([

        # 1. Hoverboard motor driver
        Node(
            package='hoverboard_driver',
            executable='hoverboard_node',
            name='hoverboard_driver',
            output='screen',
            parameters=[{
                'port': '/dev/hoverboard',     # udev symlink (survives USB renumber)
                'baud': 115200,
                'wheel_radius': 0.127,
                'wheel_separation': 0.531,
                'cmd_timeout': 0.5,
                'publish_rate': 50.0,
                'cmd_scale': 75.19,
                'fb_scale': 0.013299,
                'invert_left': False,
                'invert_right': False,
            }],
        ),

        # 2. RPLIDAR A1M8 - output remapped to /scan_raw
        GroupAction([
            Node(
                package='sllidar_ros2',
                executable='sllidar_node',
                name='sllidar_node',
                output='screen',
                parameters=[{
                    'serial_port': '/dev/rplidar',  # udev symlink
                    'serial_baudrate': 115200,
                    'frame_id': 'laser',
                    'scan_mode': 'Sensitivity',
                }],
                remappings=[('/scan', '/scan_raw')],
            ),
        ]),

        # 3. Laser filter chain - /scan_raw -> filtered /scan
        Node(
            package='laser_filters',
            executable='scan_to_scan_filter_chain',
            name='scan_filter_chain',
            output='screen',
            parameters=[laser_filter_config],
            remappings=[
                ('scan', '/scan_raw'),
                ('scan_filtered', '/scan'),
            ],
        ),

        # 4. Robot state publisher (URDF -> static TF)
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description}],
        ),

        # 5. Joint state publisher
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            output='screen',
        ),
    ])
