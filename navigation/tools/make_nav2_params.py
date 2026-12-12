#!/usr/bin/env python3
"""
make_nav2_params.py — write a tuned copy of the TurtleBot3 Nav2 settings
for the hospital project. The installed TurtleBot3 files are NOT changed.

Changes:
  1. Rotation Shim in front of DWB: the robot turns in place quickly to face
     its path before driving (DWB alone turns very slowly).
  2. Smaller safety buffer (inflation) so the robot isn't "stuck" near the
     nurses' station and fits through doorways more easily.

Usage:  python3 make_nav2_params.py
Output: ~/ros2_ws/hospital_nav2_params.yaml
"""
import glob
import os
import sys

import yaml

model = os.environ.get('TURTLEBOT3_MODEL', 'burger')
distro = os.environ.get('ROS_DISTRO', 'jazzy')
base = f'/opt/ros/{distro}/share/turtlebot3_navigation2/param'
# Prefer the file for this ROS version; never fall back to another distro's
for src in (f'{base}/{distro}/{model}.yaml', f'{base}/{model}.yaml'):
    if os.path.exists(src):
        break
else:
    found = glob.glob(f'{base}/**/{model}.yaml', recursive=True)
    sys.exit(f'No {distro} settings file found for {model}. Files present:\n  '
             + '\n  '.join(found) + '\nSend this output to Claude.')
params = yaml.safe_load(open(src))
print(f'Read TurtleBot3 settings from: {src}')


def node(name):
    """Find a node's ros__parameters block (handles optional namespaces)."""
    for key, val in params.items():
        if key == name and isinstance(val, dict) and 'ros__parameters' in val:
            return val['ros__parameters']
        if isinstance(val, dict) and name in val and 'ros__parameters' in val[name]:
            return val[name]['ros__parameters']
    return None


# ---- 1. Rotation Shim wrapping DWB -------------------------------------
ctrl = node('controller_server')
if ctrl is None:
    sys.exit('controller_server settings not found — send this output to Claude.')
plugin_names = ctrl.get('controller_plugins', ['FollowPath'])
fp_name = plugin_names[0]
fp = ctrl.setdefault(fp_name, {})
primary = fp.get('plugin', 'dwb_core::DWBLocalPlanner')
if 'rotation_shim' in primary.lower():
    print('Rotation Shim already set up — leaving controller as is.')
else:
    fp['plugin'] = 'nav2_rotation_shim_controller::RotationShimController'
    fp['primary_controller'] = primary
    fp['angular_dist_threshold'] = 0.6          # turn in place if path is > ~35° off
    fp['forward_sampling_distance'] = 0.5
    fp['rotate_to_heading_angular_vel'] = 1.5   # rad/s while turning in place
    fp['max_angular_accel'] = 3.0
    fp['simulate_ahead_time'] = 1.0
    fp['rotate_to_goal_heading'] = False
    print(f'Controller: Rotation Shim -> {primary}')
max_vx = fp.get('max_vel_x')
max_th = fp.get('max_vel_theta')
print(f'Driving limits kept from TurtleBot3: max_vel_x={max_vx}, max_vel_theta={max_th}')

# Progress checker: count turning in place as progress (the default only
# counts driving, so a slow final turn at the goal was reported as "stuck").
# Goal checker: a delivery robot doesn't need to face a set direction at the
# door, so accept any heading once it's within 0.25 m of the spot.
for k, v in ctrl.items():
    if not isinstance(v, dict):
        continue
    plugin = str(v.get('plugin', ''))
    if 'ProgressChecker' in plugin:
        v['plugin'] = 'nav2_controller::PoseProgressChecker'
        v['required_movement_radius'] = 0.3
        v['required_movement_angle'] = 0.3
        v['movement_time_allowance'] = 30.0
        print(f'{k}: PoseProgressChecker (turning counts as progress)')
    elif 'GoalChecker' in plugin:
        v['xy_goal_tolerance'] = 0.25
        v['yaw_goal_tolerance'] = 3.14
        print(f'{k}: arrive within 0.25 m, any heading')

# ---- 2. Smaller inflation (safety buffer) ------------------------------
for cm in ('local_costmap', 'global_costmap'):
    c = node(cm)
    if c is None:
        continue
    infl = c.get('inflation_layer')
    if isinstance(infl, dict):
        old = (infl.get('inflation_radius'), infl.get('cost_scaling_factor'))
        infl['inflation_radius'] = 0.45
        infl['cost_scaling_factor'] = 5.0
        print(f'{cm}: inflation_radius {old[0]} -> 0.45, cost_scaling {old[1]} -> 5.0')

out = os.path.expanduser('~/ros2_ws/hospital_nav2_params.yaml')
os.makedirs(os.path.dirname(out), exist_ok=True)
with open(out, 'w') as f:
    yaml.safe_dump(params, f, sort_keys=False)
print(f'\nWrote {out}')
print('Use it with:\n  ros2 launch turtlebot3_navigation2 navigation2.launch.py '
      'use_sim_time:=True map:=$HOME/maps/hospital.yaml '
      'params_file:=$HOME/ros2_ws/hospital_nav2_params.yaml')
