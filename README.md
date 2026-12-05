# Hospital Medication Delivery Robot

CSCI 4551 group project at the University of Minnesota.

This contains our Gazebo hospital environment and two scripted nurses that move between rooms and pause in hallways. Robot navigation, perception, and delivery scheduling are still being integrated.

## Team

- Carson: Environment and nurse routes
- Emily: Perception
- Fatoumah: Navigation
- John: Delivery scheduling

## Setup

Use a school computer with ROS 2 Jazzy, Gazebo Sim 8, and Python 3. Open a terminal in the repository folder and run:

```bash
bash scripts/setup_assets.sh
```

This downloads the required models. Internet access is needed during setup.

## Run

In Terminal 1:

```bash
bash scripts/launch_world.sh
```

In Terminal 2, from the same folder:

```bash
bash scripts/launch_nurses.sh
```

Press Play in Gazebo.

Nurse controls:
- Use Gazebo's Pause/Play button to pause or resume.
- Press Ctrl+C in Terminal 2 to stop the nurses.
- Restart the nurse script to reset both routes.

## Files

- `worlds/`: Hospital environment
- `scripts/`: Setup, launch, and nurse scripts
- `config/`: Nurse routes and delivery coordinates
- `models/`: Local hospital models

The nurses follow fixed routes without walking animations or reacting to the robot. Robot detection and waiting behavior still need integration testing.

## Credits

Model sources are listed in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
