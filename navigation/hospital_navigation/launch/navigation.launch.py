"""Starts navigation_node. Gazebo + Nav2 must already be running (see README)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('hospital_navigation')
    waypoints = LaunchConfiguration('waypoints_file')
    params = LaunchConfiguration('params_file')

    return LaunchDescription([
        DeclareLaunchArgument('waypoints_file',
                              default_value=os.path.join(share, 'config', 'emergency_spacious_locations.json')),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(share, 'config', 'navigation_params.yaml')),
        Node(
            package='hospital_navigation',
            executable='navigation_node',
            name='navigation_node',
            output='screen',
            parameters=[params, {'waypoints_file': waypoints}],
        ),
    ])
