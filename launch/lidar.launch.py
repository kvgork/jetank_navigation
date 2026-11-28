#!/usr/bin/env python3
"""
Launch file for hardware LiDAR laser scan.

Launches the RPLidar hardware driver (publishes /scan_raw) and
scan_sector_filter, which republishes /scan with the sectors that only see
the robot itself (the arm in front of the lidar) blanked to NaN.

Usage:
  ros2 launch jetank_navigation lidar.launch.py
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    config = PathJoinSubstitution([
        FindPackageShare('jetank_navigation'), 'config', 'rplidar_c1m1.yaml'
    ])

    return LaunchDescription([
        Node(
            package='rplidar_ros',
            executable='rplidar_node',
            name='rplidar_node',
            output='screen',
            parameters=[config],
            remappings=[('scan', '/scan_raw')],
        ),
        Node(
            package='jetank_navigation',
            executable='scan_sector_filter.py',
            name='scan_sector_filter',
            output='screen',
            # Robot frame, 0 = forward: the arm base in front of the lidar
            # returns at 8-12 cm between about -15 and +27 deg (2026-11-28).
            parameters=[{'scan_in': '/scan_raw', 'scan_out': '/scan',
                         'exclude_sectors_deg': [-40.0, 40.0]}],
        ),
    ])
