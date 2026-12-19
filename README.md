# Hospital Medication Delivery Robot

CSCI 4551 group project at the University of Minnesota.

This project uses ROS 2 and Gazebo to simulate a robot delivering medication in a hospital. It includes a furnished emergency department, a TurtleBot3 Burger, two moving nurses, navigation, obstacle detection, and delivery scheduling.

## Team

- Carson: Hospital environment, nurse routes, and setup and environment check script
- Emily: Perception
- Fatoumah: Navigation
- John: Delivery scheduling

## Requirements

Use Linux with these installed:

- ROS 2 Jazzy
- Gazebo Sim 8 (Harmonic)
- Python 3, Python YAML support, and colcon
- TurtleBot3 simulation and navigation packages
- Nav2, including Simple Commander and the Rotation Shim controller
- `ros_gz_sim` and `ros_gz_bridge`
- Gazebo Python bindings: `gz.transport13` and `gz.msgs10`

Use a graphical desktop for Gazebo and RViz. Internet access is needed to download the hospital models.

The scripts use `/opt/ros/jazzy/setup.bash` by default. Set `ROS_SETUP` to another Jazzy setup file if needed. Set `HOSPITAL_WS` to use a workspace other than `~/hospital_scheduler_ws`. Use the same settings in both terminals.

## Setup

### 1. Download the project

```bash
git clone https://github.com/23perryC/hospital-delivery-robot.git
cd hospital-delivery-robot
```

If you downloaded a ZIP, extract it and open a terminal in the project folder.

### 2. Check the environment and download models

```bash
source "${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
bash scripts/setup_assets.sh
```

This checks the hospital files and required environment software, downloads the models, and checks that they are available. It does not install ROS or Nav2 and does not test robot movement. Fix any reported errors before continuing.

### 3. Build the packages

From the project folder:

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

Keep the project folder in the same location and rebuild after package changes.

### 4. Run the scheduler tests

From the project folder:

```bash
PYTHONPATH="scheduling/hospital_delivery_scheduler${PYTHONPATH:+:$PYTHONPATH}" \
  python3 -m unittest discover \
  -s scheduling/hospital_delivery_scheduler/test -v
```

The four tests check job validation, queue order, pickup and delivery order, and failure handling. They do not run the robot.

## Start the project

Close older simulations first. In Terminal 1, from the project folder:

```bash
bash scripts/launch_project.sh
```

This checks the required packages and assets, starts the Gazebo server, and spawns the robot. After robot sensor messages are available, it opens the Gazebo window and starts the remaining components. Gazebo starts playing automatically.

The launcher creates a separate Gazebo partition for each run to avoid interference from older simulations. The partition name is printed in the terminal. If you run `gz topic` or `gz service` in another terminal, set `GZ_PARTITION` to that printed name first. ROS delivery commands do not need it.

Wait for this message before sending a job:

```text
Ready. Submit /delivery_job from another terminal. Ctrl+C stops the project.
```

If startup times out, check the terminal messages. The combined launcher stalled during localization in earlier testing, so reaching the ready message should be checked on your computer.

For server software rendering:

```bash
SOFTWARE_RENDERING=1 bash scripts/launch_project.sh
```

By default, the launcher clears `LIBGL_ALWAYS_SOFTWARE`. The Gazebo window opens separately with that variable unset, even when server software rendering is selected.

## Send a delivery

In Terminal 2:

```bash
source "${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
source "${HOSPITAL_WS:-$HOME/hospital_scheduler_ws}/install/setup.bash"

ros2 topic pub --once /delivery_job std_msgs/msg/String \
  "data: '{\"id\":\"demo-1\",\"destination\":\"patient_3\",\"priority\":\"routine\"}'"
```

Use the same `ROS_DOMAIN_ID` in both terminals if you set one.

Use a new job ID for each request. Change `priority` to `urgent` for an urgent job. Urgent jobs go before waiting routine jobs but do not interrupt the active job.

Each job sends the robot to the pharmacy and then to the requested destination. Arrival represents pickup or delivery; there is no physical medicine handoff. When the queue is empty, the robot stays at its last destination.

Other destinations include `patient_1` through `patient_7`, `urgent_care`, and `treatment_1` through `treatment_3`. The waypoint list is in:

```text
navigation/hospital_navigation/config/emergency_spacious_locations.json
```

While using the scheduler, send jobs through `/delivery_job` rather than sending separate navigation requests to `/delivery_request`.

## Watch progress and stop

View delivery events in Terminal 2:

```bash
ros2 topic echo /delivery_job_status
```

A successful job reports `queued`, pharmacy dispatch, `picked_up`, room dispatch, and `delivered`. It may also report `waiting` and `resuming`.

For navigation details:

```bash
ros2 topic echo /navigation_status
```

Navigation results are saved to `/tmp/nav_results.csv`. Copy the file elsewhere to keep it. Job status messages are not automatically saved.

Use Gazebo's Pause/Play button to pause or resume the simulation. Press Ctrl+C in Terminal 1 to stop the combined launch, including the server and GUI. Restarting clears the scheduler queue and resets the nurse routes. Navigation's wall-clock timers continue while Gazebo is paused.

## What the components do

- Gazebo provides the hospital, robot, and moving nurses.
- AMCL estimates the robot's position using the map and LiDAR.
- Nav2 plans routes and controls movement.
- Perception reports obstacles ahead so navigation can wait or resume.
- The scheduler selects jobs and handles pharmacy pickup and room delivery.

The launcher uses the `robot_home` starting pose at `(12.33, 12.34)` with yaw `-1.57`. Perception defaults to a 1.0 m detection distance and a front angle of ±45 degrees.

## Recorded demo and results

The final report and `Medication_Delivery_Demo.mp4` are submitted separately with the project. The video is played at 27× speed.

The recorded successful run used manual startup. It began at the pharmacy at `(4.7, 2.0)`, with the same initial pose supplied to AMCL. Perception used a 0.8 m detection distance and a front angle of ±25 degrees. These differ from the launcher's defaults above.

The robot registered pickup at the pharmacy, waited as a nurse crossed near its path, resumed, and completed delivery to Room 3.

| Measurement | Recorded result |
| --- | --- |
| Room 3 travel time | 545.1 seconds of wall-clock time |
| Reported position error | 0.257 m |
| Waiting intervals | 1 |
| Waiting time | About 4.86 seconds |

The robot started at the pharmacy, so pickup did not require a separate trip. Simulation ran below real-time speed, which increased the recorded wall-clock travel time. One successful route does not show that every hospital destination works reliably.

## Limitations

- The combined launcher needs more testing. Earlier startup stalled during localization, and a later shutdown required forced termination.
- Nurses follow fixed routes and do not react to the robot. Their movement can overlap it.
- Walls and equipment can trigger perception, so detection settings may need adjustment.
- Navigation may report arrival after a failed Nav2 task if its estimated position is within 0.5 m of the goal.
- Jobs are stored in memory and are lost when the scheduler restarts. There is no scheduler job timeout.
- Urgent-priority behavior was checked in scheduler tests, but needs more testing with the full simulation.

## Files

- `launch/`: Combined project launch file
- `worlds/`: Hospital world
- `scripts/`: Setup, startup, checks, and nurse controller
- `config/`: Nurse routes and environment settings
- `models/`: Local hospital models
- `navigation/`: Robot navigation, map, and earlier results
- `perception/`: LiDAR obstacle detection
- `scheduling/`: Delivery scheduler and tests
- `third_party/`: Model licenses and notices

## Credits and AI assistance

Third-party model sources are listed in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

ChatGPT assisted with the setup and checking scripts, as well as the combined launcher script. The final report will describe the scope of AI assistance and include the prompts and chat logs used, as required by the instructor.
