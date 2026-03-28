#!/usr/bin/env python3
"""
mjx_bringup.launch.py
Launches the full MJX RC 14209 autonomous stack.

On Jetson (no RViz):
  ros2 launch mjx_bringup mjx_bringup.launch.py

On laptop (with RViz):
  ros2 launch mjx_bringup mjx_bringup.launch.py use_rviz:=true

Joystick mode (manual drive, no Nav2):
  ros2 launch mjx_bringup mjx_bringup.launch.py use_nav2:=false
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    pkg_mjx_description = get_package_share_directory('mjx_description')
    pkg_mjx_bringup     = get_package_share_directory('mjx_bringup')

    urdf_file  = os.path.join(pkg_mjx_description, 'urdf', 'mjx_14209.urdf')
    rviz_file  = os.path.join(pkg_mjx_bringup,     'config', 'mjx_rviz.rviz')
    slam_file  = os.path.join(pkg_mjx_bringup,     'config', 'slam_toolbox_params.yaml')
    nav2_file  = os.path.join(pkg_mjx_bringup,     'config', 'nav2_params.yaml')

    use_rviz = LaunchConfiguration('use_rviz')
    use_nav2 = LaunchConfiguration('use_nav2')

    return LaunchDescription([

        DeclareLaunchArgument('use_rviz', default_value='false',
                              description='Launch RViz2 (laptop only)'),
        DeclareLaunchArgument('use_nav2', default_value='true',
                              description='Launch Nav2 navigation stack'),

        # ── 1. Robot State Publisher ──────────────────────────
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': open(urdf_file).read(),
                'use_sim_time': False,
            }]
        ),

        # ── 2. YDLiDAR G2 Driver ─────────────────────────────
        Node(
            package='ydlidar_ros2_driver',
            executable='ydlidar_ros2_driver_node',
            name='ydlidar_node',
            output='screen',
            parameters=[{
                'port':             '/dev/ttyUSB0',
                'baudrate':         230400,
                'lidar_type':       1,
                'frame_id':         'lidar_link',
                'resolution_fixed': True,
                'auto_reconnect':   True,
                'reversion':        False,
                'angle_min':        -180.0,
                'angle_max':         180.0,
                'range_min':         0.12,
                'range_max':         16.0,
                'ignore_array':     '',
                'samp_rate':         5,
            }],
        ),

        # ── 3. Odometry node ─────────────────────────────────
        Node(
            package='mjx_bringup',
            executable='mjx_odometry',
            name='mjx_odometry',
            output='screen',
        ),

        # ── 4. SLAM Toolbox ───────────────────────────────────
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[slam_file],
        ),

        # ── 5. Nav2 Bringup (autonomous mode) ────────────────
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                os.path.join(
                    get_package_share_directory('nav2_bringup'),
                    'launch', 'navigation_launch.py'
                )
            ]),
            launch_arguments={
                'params_file': nav2_file,
                'use_sim_time': 'false',
            }.items(),
            condition=IfCondition(use_nav2),
        ),

        # ── 6. Twist Bridge (Nav2 → Arduino serial) ───────────
        Node(
            package='twist_bridge',
            executable='twist_bridge',
            name='twist_bridge',
            output='screen',
            condition=IfCondition(use_nav2),
        ),

        # ── 7. Manual drive nodes (joystick mode) ────────────
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            output='screen',
            condition=UnlessCondition(use_nav2),
        ),
        Node(
            package='sop_mapper',
            executable='mapping_node',
            name='mapping_node',
            output='screen',
            condition=UnlessCondition(use_nav2),
        ),
        Node(
            package='serial_bridge',
            executable='serial_bridge',
            name='serial_bridge',
            output='screen',
            condition=UnlessCondition(use_nav2),
        ),

        # ── 8. RViz2 (laptop only) ────────────────────────────
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_file],
            condition=IfCondition(use_rviz),
        ),

    ])
