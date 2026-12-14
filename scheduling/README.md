# Delivery scheduling setup and test guide

The scheduler accepts urgent and routine jobs, sends the robot to `pharmacy` for each pickup, and sends it to the requested room after the pickup waypoint reports arrival. Pickup is simulated by that arrival event. Urgent jobs go ahead of queued routine jobs, and jobs with the same priority run in submission order. The robot finishes the active job before starting another. The queue and job IDs live in memory for the duration of the node.

## 1. Create the branch and import the files

Put `delivery-scheduling.zip` in `~/Downloads` **on the Linux machine**. If Linux has a desktop or a browser, you can download the ZIP there. If you connect remotely over SSH, run `mkdir -p ~/Downloads` in the remote Linux shell, then run this in **local Windows PowerShell**. Replace `YOUR_USER@YOUR_HOST` with the same SSH destination you normally use.

```powershell
scp 'C:\Users\jjkhu\Documents\Codex\2026-12-13\are-y\outputs\delivery-scheduling.zip' 'YOUR_USER@YOUR_HOST:~/Downloads/'
```

If you connect through a browser lab, use its file-upload feature. In VS Code Remote SSH, open the remote `Downloads` folder and upload the ZIP through the Explorer. Back in the remote terminal, run `ls -lh ~/Downloads/delivery-scheduling.zip` to verify the transfer. Run the remaining commands on remote Linux. If you have a terminal-only session, you can complete the Python tests and ROS smoke test there. For the Gazebo test below, use the lab's remote desktop or another session that can display the Gazebo window and its **Play** control.

If you do not have a clone yet, make one with these commands. If you already have a clone, use its path in the `cd` command below.

```bash
cd ~
git clone https://github.com/23perryC/hospital-delivery-robot.git
```

From the repository root, check `git status --short`. If it lists work in progress, keep it in its existing branch or commit it before continuing. Then create the branch from the latest `main` fetched from GitHub.

```bash
cd ~/hospital-delivery-robot
git status --short
git fetch origin main
git switch --no-track -c delivery-scheduling origin/main
unzip ~/Downloads/delivery-scheduling.zip -d .
git status --short
```

If you already created `delivery-scheduling`, use `git switch delivery-scheduling` and check `git log -5 --oneline` before importing. If `unzip` asks to overwrite an existing file, choose `N` to preserve the existing files and compare the two copies. The ZIP adds `scheduling/README.md` and `scheduling/hospital_delivery_scheduler/`. Keep the entire package directory, including the empty file in `resource/`. Its main files are:

| Path within `scheduling/hospital_delivery_scheduler/` | Purpose |
| --- | --- |
| `hospital_delivery_scheduler/scheduler.py` | Priority queue and pharmacy-to-room sequencing |
| `hospital_delivery_scheduler/scheduler_node.py` | ROS topics and per-job status |
| `config/navigation_scheduler_params.yaml` | Navigation parameters with automatic pharmacy return disabled |
| `package.xml`, `setup.py`, `setup.cfg`, `resource/` | ROS 2 package metadata and executable entry point |
| `test/` | Python queue tests and ROS topic smoke test |

## 2. Build the ROS 2 packages

These commands assume the team's ROS 2 Jazzy setup on Linux. The simulation also uses Gazebo Sim 8, TurtleBot3 and Nav2. Start by checking that Jazzy and `colcon` are available. The build below uses a separate workspace and reads source files directly from the repo.

```bash
source /opt/ros/jazzy/setup.bash
command -v ros2 colcon
repo=~/hospital-delivery-robot
mkdir -p ~/hospital_scheduler_ws
cd ~/hospital_scheduler_ws
colcon build --symlink-install \
  --base-paths "$repo/navigation/hospital_navigation" \
               "$repo/perception/hospital_perception" \
               "$repo/scheduling/hospital_delivery_scheduler"
source install/setup.bash
ros2 pkg executables hospital_delivery_scheduler
```

The last command should list `hospital_delivery_scheduler delivery_scheduler_node`. Set `repo` to your actual clone path if it differs. If `/opt/ros/jazzy/setup.bash` is missing, use the school machine's ROS setup path or follow the [ROS 2 Jazzy Ubuntu install guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html). If `colcon` is missing on a machine you administer, the Ubuntu package is `python3-colcon-common-extensions`. For any failed build, check the first error before running another command.

## 3. Test the queue before opening Gazebo

Run these commands from the repo root. The first test runs with Python alone.

```bash
cd ~/hospital-delivery-robot
pkg=scheduling/hospital_delivery_scheduler
PYTHONPATH="$pkg${PYTHONPATH:+:$PYTHONPATH}" python3 -m unittest discover -s "$pkg/test" -v
```

For the ROS smoke test, open two terminals. Both use `ROS_DOMAIN_ID=73` to keep the mock replies apart from the regular simulation. Choose another unused domain and use it in both terminals if 73 is already in use. Start with a fresh scheduler process and run the following commands in order.

**Terminal A**

```bash
source /opt/ros/jazzy/setup.bash
source ~/hospital_scheduler_ws/install/setup.bash
export ROS_DOMAIN_ID=73
ros2 run hospital_delivery_scheduler delivery_scheduler_node
```

**Terminal B**

```bash
source /opt/ros/jazzy/setup.bash
source ~/hospital_scheduler_ws/install/setup.bash
export ROS_DOMAIN_ID=73
cd ~/hospital-delivery-robot
python3 scheduling/hospital_delivery_scheduler/test/smoke_scheduler.py
```

Expect a `PASS` line. The test starts a routine job, adds a second routine job and an urgent job, and supplies mock navigation replies. The first routine job finishes, then the urgent job runs and receives a simulated failure, then the second routine job runs. The test also checks that a blockage leaves the current pickup active. Stop the scheduler with Ctrl+C in Terminal A. Close the two smoke-test terminals before starting the simulation. If you rerun the smoke test, restart the scheduler so it can accept the same job IDs again.

## 4. Run the full simulation with nurses

In each new tab, run this setup first. Use the same ROS domain in every simulation tab.

```bash
source /opt/ros/jazzy/setup.bash
source ~/hospital_scheduler_ws/install/setup.bash
export TURTLEBOT3_MODEL=burger
cd ~/hospital-delivery-robot
```

If this is the first time running the project on that machine, run `bash scripts/setup_assets.sh` once. Start each of the following in its own tab. Wait for the world to load and press **Play** before continuing. Wait for the navigation terminal to report that Nav2 is active before submitting a job.

| Tab | Command |
| --- | --- |
| 1 · Gazebo world | `bash scripts/launch_world.sh` |
| 2 · Robot spawn | `ros2 launch hospital_navigation spawn_robot.launch.py x:=12.33 y:=12.34 yaw:=-1.57` |
| 3 · NPC nurses | `bash scripts/launch_nurses.sh` |
| 4 · LiDAR perception | `ros2 run hospital_perception obstacle_detection_node` |
| 5 · Nav2 | `ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=True map:="$PWD/navigation/maps/hospital.yaml" params_file:="$PWD/navigation/hospital_nav2_params.yaml"` |
| 6 · Navigation adapter | `ros2 launch hospital_navigation navigation.launch.py params_file:="$PWD/scheduling/hospital_delivery_scheduler/config/navigation_scheduler_params.yaml"` |
| 7 · Scheduler | `ros2 run hospital_delivery_scheduler delivery_scheduler_node` |

The parameters in tab 6 make the scheduler responsible for the pharmacy trip. Submit jobs through `/delivery_job` during this run so the scheduler is the only source of `/delivery_request` messages. If you override the navigation waypoint file with a custom JSON file, pass the same path to the scheduler with `--ros-args -p waypoints_file:=/absolute/path/to/waypoints.json`.

In another tab, start a status viewer with `ros2 topic echo /delivery_job_status`. In a command tab, send the first job. After it reports `dispatched`, send the other two while it is still active.

```bash
ros2 topic pub --once /delivery_job std_msgs/msg/String \
  "data: '{\"id\":\"demo-1\",\"destination\":\"patient_3\",\"priority\":\"routine\"}'"

ros2 topic pub --once /delivery_job std_msgs/msg/String \
  "data: '{\"id\":\"demo-2\",\"destination\":\"patient_3\",\"priority\":\"routine\"}'"

ros2 topic pub --once /delivery_job std_msgs/msg/String \
  "data: '{\"id\":\"demo-3\",\"destination\":\"patient_3\",\"priority\":\"urgent\"}'"
```

Look for pickup and dropoff dispatches in the job order `demo-1`, `demo-3`, `demo-2`. For each successful job the events are `queued` → `dispatched` to `pharmacy` → `picked_up` → `dispatched` to `patient_3` → `delivered`. If a nurse blocks the route, the scheduler reports `waiting` and `resuming` when navigation emits them. A failed pickup ends that job before room dispatch. A failed room leg reports `failed` and releases the next job once navigation has finished its own retries.

If a job stalls, check `ros2 topic echo /navigation_status` and `ros2 topic echo /path_blocked` in separate tabs. The scheduler waits for a matching result before advancing. If navigation shuts down mid-job, restart both navigation and the scheduler before resubmitting your jobs. If the robot repeatedly fails to reach a goal, save the job events and `/tmp/nav_results.csv` for the teammate working on navigation.

## 5. Commit and publish after testing

Run these commands from the repo root.

```bash
git branch --show-current
git add scheduling/
git diff --cached --stat
git diff --cached --check
git commit -m "Add priority-based hospital delivery scheduler"
git push -u origin delivery-scheduling
```

The branch name should be `delivery-scheduling`. Pushing to the team repo requires write access. If GitHub denies the push, ask the repo owner for access or push the branch to your fork and open a pull request into the team repo's `main`. Before committing, replace `maintainer@example.com` in `package.xml` with the maintainer address your team uses and update the license field if your team has selected one.
