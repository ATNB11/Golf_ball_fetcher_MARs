# Autonomous Golf Ball Fetcher

An autonomous robotics system built using ROS 2 Jazzy and Gazebo Sim. The system features a differential drive robot that uses computer vision and contact sensors to detect, track, and collect golf balls in a procedurally generated arena.

## Features
- Procedural World Generation: Automatically creates unique arenas with randomized ball and obstacle placement.
- Computer Vision: HSV-based color masking and contour detection for real-time target tracking.
- Robust Collection: Uses a combination of contact sensors (bumper) and visual proximity to reliably identify and remove targets.
- Position Tracking: Integrated odometry bridging for accurate navigation and waypoint following.
- Collision Avoidance: LIDAR-based safety systems with target-prioritization logic.

## Prerequisites
- ROS 2 Jazzy
- Gazebo Sim (Harmonic/Garden)
- OpenCV (python3-opencv)
- ros_gz_bridge & ros_gz_sim

## Installation

1. Source your ROS 2 environment:
   ```bash
   source /opt/ros/jazzy/setup.bash
   ```

2. Build the workspace from the root directory:
   ```bash
   colcon build --symlink-install
   ```

3. Source the workspace:
   ```bash
   source install/setup.bash
   ```

## Usage

### 1. Generate the World
Before running the simulation for the first time or to change ball counts, run the world generator:
```bash
python3 src/golf_collector/scripts/generate_world.py
```

### 2. Launch the Simulation
This starts Gazebo, spawns the robot, and initializes the ROS-Gazebo bridge:
```bash
ros2 launch golf_collector sim.launch.py
```

### 3. Run the Hunter Node
In a new terminal, start the autonomy logic:
```bash
ros2 run golf_collector golf_hunter.py
```

## Project Structure
- `scripts/golf_hunter.py`: Main autonomy and collection logic.
- `scripts/generate_world.py`: Procedural SDF world generator.
- `launch/sim.launch.py`: Simulation and bridge orchestration.
- `urdf/robot.urdf`: Robot physical and sensor description.
- `REPORT.md`: Detailed technical implementation report.
- `README.md`: This file.
