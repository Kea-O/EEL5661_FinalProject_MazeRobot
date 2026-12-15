"""Launch the LiDAR point-cloud node and the SLAM node.

Usage: ros2 launch maze_robot slam.launch.py
Watch the map in RViz: add a Map display on /map with Fixed Frame = map.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory('maze_robot'), 'config', 'slam_params.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='maze_robot',
            executable='lidar_node',
            name='lidar_point_cloud',
            output='screen',
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='maze_robot',
            executable='slam_node',
            name='slam_node',
            output='screen',
            parameters=[params, {'use_sim_time': use_sim_time}],
        ),
    ])
