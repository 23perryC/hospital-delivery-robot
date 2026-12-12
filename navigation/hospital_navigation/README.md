# hospital_navigation — navigation subsystem

Owner: Fatoumah Traore. ROS 2 Jazzy, Gazebo Sim 8 (Harmonic), TurtleBot3, Nav2.

## Fastest path to the minimum demo (pharmacy → one room)

```bash
export TURTLEBOT3_MODEL=burger      # or waffle (waffle has a camera, if Emily needs one)

# 0. Build
cd ~/ros2_ws/src && cp -r /path/to/hospital_navigation .
cd ~/ros2_ws && colcon build --packages-select hospital_navigation && source install/setup.bash

# 1. Launch Carson's hospital world (from the team repo folder)
bash scripts/setup_assets.sh     # first time only, downloads Fuel models
bash scripts/launch_world.sh
#    The TurtleBot3 must spawn at robot_start (world x=4.5, y=-6, yaw=1.5708)
#    and /scan, /odom, /tf must be bridged to ROS. Check: ros2 topic list

# 2. Make the map ONCE (drive around with teleop and cover every hallway/room)
ros2 launch turtlebot3_cartographer cartographer.launch.py use_sim_time:=True
ros2 run turtlebot3_teleop teleop_keyboard
ros2 run nav2_map_server map_saver_cli -f ~/maps/hospital
#    Tip: map WITHOUT running launch_nurses.sh, so nurses aren't baked into the map.

# 3. Start Nav2 with the saved map
ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=True map:=$HOME/maps/hospital.yaml

# 4. Waypoints come from the team's config/emergency_spacious_locations.json
#    (already copied into this package). They're Gazebo world coords; the node
#    converts them to the SLAM map frame using robot_start automatically.

# 5. Run the navigation node
ros2 launch hospital_navigation navigation.launch.py

# 6. Send a delivery (this is what John's scheduler will do)
ros2 topic pub --once /delivery_request std_msgs/String "data: patient_3"
ros2 topic echo /navigation_status
```

## Interface contract (share with the team)

| Topic | Type | Direction | Who |
|---|---|---|---|
| `/delivery_request` | `std_msgs/String` | scheduler → nav | John publishes a waypoint name; `urgent:patient_3` jumps the queue |
| `/cancel_delivery` | `std_msgs/String` | scheduler → nav | waypoint name or `all` |
| `/path_blocked` | `std_msgs/Bool` | perception → nav | Emily: `true` when a nurse blocks the passage, `false` when it's clear (publish continuously, ~5–10 Hz) |
| `/navigation_status` | `std_msgs/String` (JSON) | nav → scheduler | state updates and events: `arrived`, `failed`, `waiting`, `resuming`, `cancelled`, `rejected` |

Waypoint names are the keys in `emergency_spacious_locations.json` (`pharmacy`, `patient_1`–`patient_7`, `urgent_care`, `treatment_1`–`3`, `storage`, `reception`, ...); John's scheduler must use the same names.

## How obstacles are handled

- **Static clutter / equipment:** Nav2's costmaps (from `/scan`) plan around it automatically. No perception node is needed for this, so the minimum demo works without Emily's node.
- **Moving nurses:** when `/path_blocked` goes `true`, the robot cancels its goal and stops. When it goes `false`, it re-sends the same goal. If the passage stays blocked longer than `max_wait_s` (20 s), it clears the local costmap and replans so it can't get stuck forever.
- **Nav2 failure:** clears costmaps and retries `max_retries` times, then reports `failed`.

## Testing without teammates' nodes

```bash
# pretend a nurse steps in front of the robot, then leaves
ros2 topic pub --once /path_blocked std_msgs/Bool "data: true"
ros2 topic pub --once /path_blocked std_msgs/Bool "data: false"

# queue several deliveries plus an urgent one
ros2 topic pub --once /delivery_request std_msgs/String "data: patient_1"
ros2 topic pub --once /delivery_request std_msgs/String "data: patient_6"
ros2 topic pub --once /delivery_request std_msgs/String "data: urgent:urgent_care"
```

## Good demo routes (they cross the scripted nurses' waiting spots)

| Route | Nurse it meets |
|---|---|
| `pharmacy` → `patient_3` | route_nurse stops 10 s at (4.2, 6.3), right on this path |
| `pharmacy` → `urgent_care` / `treatment_1` | rounds_nurse stops 10 s mid-hall at (-6, -5.5) |
| `pharmacy` → `reception` / `patient_4` | rounds_nurse walks the y = -7.8 corridor |

`max_wait_s` is 20 s, longer than any nurse pause, so the robot should wait, then continue.

## Performance evaluation (proposal deliverable 4)

Each completed or failed trip is appended to `/tmp/nav_results.csv`:
`goal, outcome, travel_time_s, final_error_m, blocked_waits, retries`.
`final_error_m` is the distance between the AMCL pose and the waypoint on arrival. Run each route 5 or more times for the report table.

## Common problems

- **Robot drives to the wrong place:** the map frame isn't where the node thinks. The map must be made with the robot starting at robot_start. If your map is aligned with the Gazebo world instead, set `waypoints_in_world_frame: false` and `initial_pose: robot_start`.
- **Robot doesn't move / "Nav2 not active":** set the start pose with "2D Pose Estimate" in RViz.
- **Goal fails immediately:** the waypoint is inside an obstacle or the inflation zone. Move it into open floor.
- **Robot won't fit through doorways:** lower `inflation_radius` (try 0.25–0.35) and check `robot_radius` in the Nav2 params file (`turtlebot3_navigation2/param/<model>.yaml`).
- **Robot spins in place near the goal:** increase `xy_goal_tolerance` / `yaw_goal_tolerance` in the Nav2 params file.
