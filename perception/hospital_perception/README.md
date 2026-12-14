# Perception (Emily)
Detects obstacles in front of the TurtleBot3 using LiDAR. Considers the path blocked if an obstacle is within 0.8 m and within 30° of either side of the robot's forward direction. This folder was added and nurse_route.json was modified.

## What's here
- `perception/hospital_perception/`: my ROS 2 package (obstacle detection node)
- `obstacle_detection_node.py`: processes LiDAR scans from /scan and detects nearby obstacles

## How to connect
- **Scheduler (John):** send a location name like patient_3 on /delivery_request (std_msgs/String)
- **Perception:** I send true (blocked) or false (clear) on /path_blocked (std_msgs/Bool)
- **Status (Fatoumah):** publish progress on /navigation_status (e.g. "arrived")

## One-time setup (from the repo folder)
    mkdir -p ~/ros2_ws/src && cp -r navigation/hospital_navigation perception/hospital_perception ~/ros2_ws/src/
    cd ~/ros2_ws && colcon build --packages-select hospital_navigation hospital_perception
    echo 'export TURTLEBOT3_MODEL=burger' >> ~/.bashrc
    echo 'source ~/ros2_ws/install/setup.bash' >> ~/.bashrc
Then open a new terminal.
Note: If you make changes to code, then copy the updated packages into ~/ros2_ws/src/ and rebuild before testing.

## How to run (one tab per step, from the repo folder)
1. Start the world: `SOFTWARE_RENDERING=0 bash scripts/launch_world.sh` (press Play)
2. Add the robot: `ros2 launch hospital_navigation spawn_robot.launch.py x:=12.33 y:=12.34 yaw:=-1.57` (the robot starts in the hallway in the top-right corner of the hospital, near patient room 7)
3. Add the two nurses: `bash scripts/launch_nurses.sh`
4. Start perception: `ros2 run hospital_perception obstacle_detection_node`
5. Start Nav2: `ros2 launch turtlebot3_navigation2 navigation2.launch.py use_sim_time:=True map:=$PWD/navigation/maps/hospital.yaml params_file:=$PWD/navigation/hospital_nav2_params.yaml`
6. Start navigation: `ros2 launch hospital_navigation navigation.launch.py`
7. Send a delivery: `ros2 topic pub --once /delivery_request std_msgs/String "data: patient_3"`