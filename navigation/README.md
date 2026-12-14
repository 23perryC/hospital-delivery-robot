# Navigation (Fatoumah)

Moves the TurtleBot3 to delivery locations using Nav2. Only this folder was added; no existing files were changed.

## What's here
- `hospital_navigation/`: my ROS 2 package (navigation node + robot spawn)
- `maps/`: the navigation map
- `hospital_nav2_params.yaml`: Nav2 settings
- `tools/`: scripts that made the map and the settings
- `nav_results_*.csv`: test results

## How to connect
- **Scheduler (John):** send a location name like `patient_3` on `/delivery_request` (std_msgs/String)
- **Perception (Emily):** send `true` (blocked) or `false` (clear) on `/path_blocked` (std_msgs/Bool)
- **Status:** I publish progress on `/navigation_status` (e.g. "arrived")

## One-time setup (from the repo folder)
    mkdir -p ~/ros2_ws/src && cp -r navigation/hospital_navigation ~/ros2_ws/src/
    cd ~/ros2_ws && colcon build --packages-select hospital_navigation
    echo 'export TURTLEBOT3_MODEL=burger' >> ~/.bashrc
    echo 'source ~/ros2_ws/install/setup.bash' >> ~/.bashrc
Then open a new terminal.

## How to run (one tab per step, from the repo folder)
1. Start the world: `SOFTWARE_RENDERING=0 bash scripts/launch_world.sh` (press Play)
2. Add the robot: `ros2 launch hospital_navigation spawn_robot.launch.py x:=12.33 y:=12.34 yaw:=-1.57`
   (the robot starts in the hallway in the top-right corner of the hospital, near patient room 7)
3. Start Nav2: `ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=True map:=$PWD/navigation/maps/hospital.yaml params_file:=$PWD/navigation/hospital_nav2_params.yaml`
4. Start navigation: `ros2 launch hospital_navigation navigation.launch.py`
5. Send a delivery: `ros2 topic pub --once /delivery_request std_msgs/String "data: patient_3"`

## Test results (12/11)
The robot stopped on the yellow goal pad (checked in Gazebo).

| Delivery | Time | How close it stopped |
|---|---|---|
| patient_3 | 756.5 s | 0.43 m |
| pharmacy (return trip) | 458.4 s | 0.22 m |
