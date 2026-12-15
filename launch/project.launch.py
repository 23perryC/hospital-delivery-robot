"""Run from the checkout so maps, routes and the world stay together."""
import json
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, GroupAction, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parents[1]

def include(package, filename, **arguments):
    path = Path(get_package_share_directory(package)) / 'launch' / filename
    # Nav2 and our adapter both declare params_file. Keep their arguments local.
    return GroupAction(actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(path)), launch_arguments=arguments.items())])


def stopped(event, context):
    if not context.is_shutdown:
        raise RuntimeError(f'{event.process_name} stopped unexpectedly (exit {event.returncode}). '
                           'Check its output above.')

def after(stage, *actions):
    """A short-lived probe unlocks the next stage only on success."""
    def finished(event, context):
        if context.is_shutdown:
            return
        if event.returncode:
            raise RuntimeError(f'{stage} readiness failed. See diagnostics above.')
        return list(actions)

    return ExecuteProcess(cmd=[sys.executable, str(ROOT / 'scripts/wait_ready.py'), stage],
                          output='screen', on_exit=finished)

def generate_launch_description():
    nav = ROOT / 'navigation'
    params = ROOT / 'scheduling/hospital_delivery_scheduler/config/navigation_scheduler_params.yaml'
    locations = Path(get_package_share_directory('hospital_navigation')) / 'config/emergency_spacious_locations.json'
    home = json.loads(locations.read_text())['robot_home']
    world = ExecuteProcess(cmd=['gz', 'sim', '-s', '-r', str(ROOT / 'worlds/emergency_two_nurses.sdf')],
                           output='screen', on_exit=stopped)
    spawn = include('hospital_navigation', 'spawn_robot.launch.py', world='emergency_department',
                    **{key: str(home[key]) for key in ('x', 'y', 'yaw')})
    # The manual wrapper requires a TTY. Its actual route program needs none.
    gui = ExecuteProcess(
        cmd=['env', '-u', 'LIBGL_ALWAYS_SOFTWARE', 'gz', 'sim', '-g'],
        output='screen', on_exit=stopped)

    nurses = ExecuteProcess(cmd=[sys.executable, str(ROOT / 'scripts/two_nurse_routes.py')],
                            output='screen', on_exit=stopped)
    lidar = Node(package='hospital_perception', executable='obstacle_detection_node',
                 output='screen', on_exit=stopped)
    nav2 = include('turtlebot3_navigation2', 'navigation2.launch.py', use_sim_time='True',
                   map=str(nav / 'maps/hospital.yaml'), params_file=str(nav / 'hospital_nav2_params.yaml'))
    adapter = include('hospital_navigation', 'navigation.launch.py', params_file=str(params))
    scheduler = Node(package='hospital_delivery_scheduler', executable='delivery_scheduler_node',
                     output='screen', on_exit=stopped)
    ready = LogInfo(msg='Ready. Submit /delivery_job from another terminal. Ctrl+C stops the project.')
    # The adapter supplies the initial pose, so localization must come after it.
    return LaunchDescription([
        world,
        after('world', spawn,
              after('robot', gui, nurses, lidar, nav2,
                    after('nav2', adapter,
                          after('localization', scheduler,
                                after('scheduler', ready)))))
    ])
