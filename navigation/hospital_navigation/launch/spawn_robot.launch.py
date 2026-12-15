"""
Spawns the TurtleBot3 into the ALREADY RUNNING hospital world
(started with Carson's `bash scripts/launch_world.sh`) and bridges its
topics to ROS 2 so Nav2 / SLAM can use them.

  ros2 launch hospital_navigation spawn_robot.launch.py

Default pose = robot_start from emergency_spacious_locations.json
(world x=4.5, y=-6.0, yaw=1.5708).
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    model = os.environ.get('TURTLEBOT3_MODEL', 'burger')
    tb3_gz = get_package_share_directory('turtlebot3_gazebo')
    model_sdf = os.path.join(tb3_gz, 'models', f'turtlebot3_{model}', 'model.sdf')
    bridge_yaml = os.path.join(tb3_gz, 'params', f'turtlebot3_{model}_bridge.yaml')
    for p in (model_sdf, bridge_yaml):
        if not os.path.exists(p):
            raise FileNotFoundError(f'Missing TurtleBot3 file: {p}')

    # Gazebo resolves model:// URIs via GZ_SIM_RESOURCE_PATH, which the world
    # launch script may override. Rewrite them as absolute file:// paths so the
    # robot's meshes load regardless of how Gazebo was started.
    models_dir = os.path.join(tb3_gz, 'models')
    with open(model_sdf) as f:
        sdf = f.read().replace('model://', f'file://{models_dir}/')
    # Keep the file available until the separate Gazebo spawn process reads it.
    with tempfile.NamedTemporaryFile(
        mode='w', prefix=f'turtlebot3_{model}_abs_', suffix='.sdf', delete=False
    ) as f:
        f.write(sdf)
        model_sdf = f.name

    world = LaunchConfiguration('world')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    yaw = LaunchConfiguration('yaw')

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='emergency_department'),
        DeclareLaunchArgument('x', default_value='4.5'),
        DeclareLaunchArgument('y', default_value='-6.0'),
        DeclareLaunchArgument('yaw', default_value='1.5708'),

        # Publishes the robot's TF tree (base_link, base_scan, wheels...)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(tb3_gz, 'launch', 'robot_state_publisher.launch.py')),
            launch_arguments={'use_sim_time': 'true'}.items(),
        ),

        # Put the robot into the running Gazebo world
        Node(
            package='ros_gz_sim', executable='create', output='screen',
            arguments=['-world', world, '-name', f'turtlebot3_{model}',
                       '-file', model_sdf,
                       '-x', x, '-y', y, '-z', '0.01', '-Y', yaw],
        ),

        # Gazebo <-> ROS topics: /clock /scan /odom /tf /cmd_vel /imu /joint_states
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', output='screen',
            parameters=[{'config_file': bridge_yaml, 'use_sim_time': True}],
        ),
    ])
