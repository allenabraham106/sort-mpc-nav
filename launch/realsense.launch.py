from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen'
        ),
        Node(
            package='sort_mpc_nav',
            executable='sort_tracker.py',
            name='sort_tracker',
            output='screen'
        ),
        Node(
            package='sort_mpc_nav',
            executable='mpc_planner.py',
            name='mpc_planner',
            output='screen'
        ),
        Node(
            package='sort_mpc_nav',
            executable='perception_node.py',
            name='perception',
            output='screen'
        ),
        Node(
            package='realsense2_camera',
            executable='realsense2_camera_node',
            name='realsense',
            output='screen',
            parameters=[{'enable_infra1': False, 'enable_infra2': False}]
        ),
    ])
