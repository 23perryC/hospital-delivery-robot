# Hospital Medication Delivery Robot

CSCI 4551 group project at the University of Minnesota.

This project simulates a hospital medication delivery robot using ROS 2 and Gazebo. It includes a furnished emergency department, two moving nurses, a TurtleBot3 Burger, Nav2 navigation, LiDAR obstacle detection, and a priority-based delivery scheduler.

## Team

- Carson: Hospital environment and nurse routes
- Emily: Perception
- Fatoumah: Navigation
- John: Delivery scheduling

## Requirements

Use a Linux computer with the following dependencies installed:

- ROS 2 Jazzy
- Gazebo Sim 8 (Harmonic)
- Python 3 and colcon
- TurtleBot3 simulation and navigation packages
- Nav2, including Simple Commander and the Rotation Shim controller
- `ros_gz_sim` and `ros_gz_bridge`
- Python YAML support
- Gazebo Python bindings: `gz.transport13` and `gz.msgs10`

Use a graphical session for Gazebo and RViz. Internet access is needed for the initial hospital model downloads.

The scripts use `/opt/ros/jazzy/setup.bash` by default.

## Download and setup

### 1. Download the repository

```bash
git clone https://github.com/23perryC/hospital-delivery-robot.git
cd hospital-delivery-robot
```

If you downloaded a ZIP, extract it and open a terminal in the extracted repository folder.

### 2. Check the environment and download assets

```bash
source "${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
bash scripts/setup_assets.sh
```

The setup script checks the hospital files and runtime dependencies, downloads the required models, and checks the downloaded assets.

These checks do not run the robot or verify the complete navigation, perception, and scheduling system.

### 3. Build all three ROS packages

From the repository root:

```bash
source "${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
repo="$PWD"
export HOSPITAL_WS="${HOSPITAL_WS:-$HOME/hospital_scheduler_ws}"
mkdir -p "$HOSPITAL_WS"
(
  cd "$HOSPITAL_WS" &&
  colcon build --symlink-install --base-paths \
    "$repo/navigation/hospital_navigation" \
    "$repo/perception/hospital_perception" \
    "$repo/scheduling/hospital_delivery_scheduler"
)
```

This builds directly from the repository. Keep the repository in the same location and rebuild after package changes.

If you already built all three packages together, use that workspace by setting `HOSPITAL_WS` to its absolute path.

For custom ROS or workspace locations, export `ROS_SETUP` and `HOSPITAL_WS` in both terminals used below.

### 4. Test the scheduling queue

From the repository root:

```bash
PYTHONPATH="scheduling/hospital_delivery_scheduler${PYTHONPATH:+:$PYTHONPATH}" \
  python3 -m unittest discover \
  -s scheduling/hospital_delivery_scheduler/test -v
```

These four tests check priority ordering, pickup and dropoff sequencing, failure handling, and job validation. They do not require Gazebo and do not test actual robot movement.

## Run the full project

Close previous simulations first. In Terminal 1, from the repository root:

```bash
bash scripts/launch_project.sh
```

The command loads ROS and the workspace, checks the required resources and packages, and starts the complete system.

Gazebo starts playing automatically. Wait for:

```text
Ready. Submit /delivery_job from another terminal. Ctrl+C stops the project.
```

Then submit delivery jobs from Terminal 2. Jobs are not submitted automatically.

To use software rendering:

```bash
SOFTWARE_RENDERING=1 bash scripts/launch_project.sh
```

The combined launcher does not force software rendering by default. If `LIBGL_ALWAYS_SOFTWARE` was already set in your terminal, it remains in effect.

## What the launcher does

| Component | Purpose |
| --- | --- |
| Gazebo hospital world | Loads the furnished emergency department |
| TurtleBot3 and ROS bridge | Spawns the robot and connects its sensors and commands to ROS 2 |
| Nav2 | Provides localization, path planning, and motion control |
| Delivery navigation | Sends requested waypoints to Nav2 and reports progress |
| LiDAR perception | Reports whether an obstacle is in the forward scan region |
| Two nurse routes | Moves nurses through repeatable routes |
| Delivery scheduler | Selects jobs and dispatches pickup and delivery trips |

Startup happens in stages:

1. Wait for Gazebo's robot-creation and pose-update services.
2. Spawn the robot and start its ROS bridge.
3. Wait for an advancing clock, LiDAR messages, and odometry.
4. Start the nurses, perception, and Nav2.
5. Wait for perception output, active AMCL and BT Navigator nodes, and the navigation action server.
6. Start the navigation adapter, which supplies the initial robot pose.
7. Wait for localization and the navigation request subscriber.
8. Start the scheduler and check its topic connections before displaying the ready message.

World and Nav2 readiness checks allow 180 seconds each. Other stages allow 90 seconds each. These use wall-clock time.

The launcher reads `robot_home` from the installed navigation waypoint file. The current position is x `12.33`, y `12.34`, and yaw `-1.57`. The existing spawn launch supplies z `0.01`.

It uses the scheduler-specific navigation parameters, which disable automatic idle returns to the pharmacy. The scheduler controls pharmacy pickup trips, and the robot stays at its last destination when the queue is empty.

These readiness checks do not prove that every delivery route or robot interaction works. Full simulation testing is still required.

## Submit a delivery

In Terminal 2:

```bash
source "${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
source "${HOSPITAL_WS:-$HOME/hospital_scheduler_ws}/install/setup.bash"
```

Use the same `ROS_DOMAIN_ID` in both terminals if you set one.

Submit a routine job:

```bash
ros2 topic pub --once /delivery_job std_msgs/msg/String \
  "data: '{\"id\":\"demo-1\",\"destination\":\"patient_3\",\"priority\":\"routine\"}'"
```

Submit an urgent job:

```bash
ros2 topic pub --once /delivery_job std_msgs/msg/String \
  "data: '{\"id\":\"demo-2\",\"destination\":\"urgent_care\",\"priority\":\"urgent\"}'"
```

Use a unique, nonempty ID for every job in the current scheduler session. Valid priorities are `routine` and `urgent`. Leaving out the priority defaults to `routine`.

Destinations include `patient_1` through `patient_7`, `urgent_care`, and `treatment_1` through `treatment_3`.

The scheduler excludes `pharmacy` and names beginning with `robot_` as delivery destinations. The waypoint file used by navigation and scheduling is:

```text
navigation/hospital_navigation/config/emergency_spacious_locations.json
```

Only the scheduler should publish to `/delivery_request` during the full simulation. Submit jobs through `/delivery_job`.

## View progress

In a sourced terminal:

```bash
ros2 topic echo /delivery_job_status
```

The viewer displays subsequent events. A successful job produces:

```text
queued
dispatched to pharmacy
picked_up
dispatched to destination
delivered
```

Blockages can produce `waiting` and `resuming` events. Failed or cancelled navigation can end a job before delivery.

For navigation details:

```bash
ros2 topic echo /navigation_status
```

Navigation results are written to `/tmp/nav_results.csv` with the supplied parameters. Copy that file elsewhere to keep the results. Job status events are not automatically saved to a file.

## Scheduling behavior

- Every job goes to the pharmacy before its delivery destination.
- Pickup and delivery are simulated through navigation arrival events. There is no physical medicine loading or handoff.
- Urgent jobs run before queued routine jobs.
- Jobs with the same priority run in submission order.
- The active job finishes before another starts. Urgent jobs do not interrupt an active pickup or delivery.
- A failed pickup ends the job without sending the robot to the delivery destination.
- After a failed delivery, the scheduler can dispatch the next queued job.
- Jobs and previously used IDs are stored in memory and are cleared when the scheduler restarts.

See [scheduling/README.md](scheduling/README.md) for additional scheduling tests and the separate ROS smoke test. Run mock-navigation tests separately from the live simulation.

## Component connections

| Topic | Message type | Purpose |
| --- | --- | --- |
| `/scan` | `sensor_msgs/msg/LaserScan` | Robot LiDAR measurements |
| `/path_blocked` | `std_msgs/msg/Bool` | Perception's blocked or clear result |
| `/delivery_job` | `std_msgs/msg/String` | JSON job submitted to the scheduler |
| `/delivery_job_status` | `std_msgs/msg/String` | JSON job events from the scheduler |
| `/delivery_request` | `std_msgs/msg/String` | Waypoint request from scheduling to navigation |
| `/navigation_status` | `std_msgs/msg/String` | JSON navigation states and events |
| `/cancel_delivery` | `std_msgs/msg/String` | Navigation-level cancellation; does not clear the scheduler's pending queues |

Perception's default settings check for obstacles closer than 1.0 meter within 45 degrees on either side of the forward direction. It detects scan obstacles rather than identifying nurses specifically.

Navigation attempts to wait when the path is blocked and resume when it clears. After 20 seconds of reported blockage, it attempts replanning.

## Pause and stop

- Use Gazebo's Pause/Play button to pause or resume the simulation and nurse movement.
- Navigation's wall-clock timers continue while Gazebo is paused.
- Press **Ctrl+C in Terminal 1** to stop the combined launch.
- Restart the launch to reload the world and reset nurse routes and the scheduler queue.

If startup fails, inspect the named endpoint and preceding process logs, fix the cause, and restart.

If a job stalls, inspect `/navigation_status` and `/path_blocked`. The scheduler waits for matching navigation results and has no job timeout.

## Manual environment debugging

The original launch scripts remain available for debugging. Stop the combined launcher before using them.

Terminal 1:

```bash
bash scripts/launch_world.sh
```

Terminal 2, from the same repository folder:

```bash
bash scripts/launch_nurses.sh
```

Press Play in Gazebo.

Use Gazebo's Pause/Play button to pause or resume nurse movement. Ctrl+C in Terminal 2 stops the nurse controller. Restarting it resets both routes.

## Troubleshooting checks

Run repository-only checks:

```bash
python3 scripts/check_environment.py
```

Check the installed environment dependencies and downloaded assets:

```bash
source "${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
python3 scripts/check_environment.py --runtime --assets
```

These checks do not verify complete robot behavior or ROS integration.

## Files

- `launch/`: Combined project launch file
- `worlds/`: Hospital SDF world
- `scripts/`: Setup, launchers, readiness checks, and nurse controller
- `config/`: Nurse routes, environment destinations, and asset list
- `models/`: Bundled nurses' station model
- `navigation/`: Navigation package, map, settings, and recorded results
- `perception/`: LiDAR obstacle detection package
- `scheduling/`: Delivery scheduler, navigation override settings, and tests
- `third_party/`: Original asset licenses and notices

## Current limitations

- Nurses follow fixed routes without walking animations or reacting to the robot. Pose-driven movement can overlap the robot.
- Walls and equipment can trigger perception. Detection settings may need adjustment for narrow hallways.
- Navigation can report arrival after a failed Nav2 task if the measured position error is within 0.5 meters. Scheduling uses that arrival decision.
- Scheduling does not persist jobs across restarts or detect stalled navigation through a job timeout.

## Credits and AI assistance

Third-party model sources are listed in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

ChatGPT assisted with the setup and checking scripts, as well as the combined launcher script. The final report will describe the scope of AI assistance and include the prompts and chat logs used, as required by the instructor.
