#!/usr/bin/env bash
set -eo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$root"
source scripts/_environment.sh
workspace="${HOSPITAL_WS:-$HOME/hospital_scheduler_ws}"
if [[ ! -r "$workspace/install/setup.bash" ]]; then
    echo "Missing $workspace/install/setup.bash. Build all three packages (README) or set HOSPITAL_WS." >&2
    exit 1
fi
set +u
source "$workspace/install/setup.bash"
set -u
export TURTLEBOT3_MODEL=burger PYTHONUNBUFFERED=1
# Isolate every run from old Gazebo servers and their clock publishers.
export GZ_PARTITION="hospital_${USER:-user}_$$_$(date +%s)"
echo "Gazebo partition: $GZ_PARTITION"
if [[ "${SOFTWARE_RENDERING:-0}" == 1 ]]; then
    export LIBGL_ALWAYS_SOFTWARE=1
else
    unset LIBGL_ALWAYS_SOFTWARE
fi
python3 scripts/check_environment.py --runtime --assets
command -v ros2 >/dev/null || { echo "Missing ros2 CLI. Check ROS_SETUP." >&2; exit 1; }
packages="$(ros2 pkg list)"
missing=()
for pkg in ros2launch launch_ros rclpy ros_gz_sim ros_gz_bridge robot_state_publisher \
    turtlebot3_description turtlebot3_gazebo turtlebot3_navigation2 nav2_bringup \
    nav2_simple_commander nav2_msgs lifecycle_msgs rosgraph_msgs sensor_msgs nav_msgs \
    geometry_msgs std_msgs hospital_navigation hospital_perception hospital_delivery_scheduler
do
    grep -Fxq "$pkg" <<< "$packages" || missing+=("$pkg")
done
if (( ${#missing[@]} )); then
    echo "Missing ROS packages: ${missing[*]}. Install dependencies or rebuild $workspace." >&2
    exit 1
fi
exec ros2 launch "$root/launch/project.launch.py"
