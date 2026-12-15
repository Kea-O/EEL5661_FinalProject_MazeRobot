"""Launch the full maze stack: LiDAR, SLAM, AprilTag camera, planner and controller.

Usage:
  ros2 launch maze_robot navigation.launch.py target_id:=422 tag_size:=0.14
  ros2 launch maze_robot navigation.launch.py explore:=false   # wait for an RViz goal
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('maze_robot')
    slam_params = os.path.join(share, 'config', 'slam_params.yaml')
    nav_params = os.path.join(share, 'config', 'navigation_params.yaml')

    use_sim_time = LaunchConfiguration('use_sim_time')
    target_id = LaunchConfiguration('target_id')
    tag_size = LaunchConfiguration('tag_size')
    explore = LaunchConfiguration('explore')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('target_id', default_value='422',
                              description='AprilTag 36h11 ID of the target'),
        DeclareLaunchArgument('tag_size', default_value='0.14',
                              description='Width of the black square of the tag (m)'),
        DeclareLaunchArgument('explore', default_value='true',
                              description='Search unexplored areas until the tag is seen'),
        Node(
            package='maze_robot', executable='lidar_node', name='lidar_point_cloud',
            output='screen', parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='maze_robot', executable='slam_node', name='slam_node',
            output='screen', parameters=[slam_params, {'use_sim_time': use_sim_time}],
        ),
        Node(
            package='maze_robot', executable='camera_node', name='camera_node',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'target_id': ParameterValue(target_id, value_type=int),
                'tag_size': ParameterValue(tag_size, value_type=float),
            }],
        ),
        Node(
            package='maze_robot', executable='planner_node', name='planner_node',
            output='screen',
            parameters=[nav_params, {
                'use_sim_time': use_sim_time,
                'explore': ParameterValue(explore, value_type=bool),
            }],
        ),
        Node(
            package='maze_robot', executable='controller_node', name='controller_node',
            output='screen', parameters=[nav_params, {'use_sim_time': use_sim_time}],
        ),
    ])
