# R2-D2 Autonomous Cleaning & Exploration Robot

A ROS 2 autonomous mobile robot capable of self-exploration (Mapping) and complete floor coverage (Cleaning) using Gazebo and the Nav2 stack.

## Description

R2-D2 is a differential drive robot designed for autonomous service tasks. It features a complete autonomy stack that allows it to:
1.  **Explore**: Autonomously navigate an unknown environment to build a map (Frontier Exploration).
2.  **Clean**: Systematically cover the entire free space of a known map using a room-by-room zigzag pattern (Coverage Planning).

The system integrates Lidar-based SLAM, real-time obstacle avoidance, and computer vision for frontier detection and room segmentation.

## Demo

<p align="center">
  <img src="media/gazebo.png" alt="Gazebo Simulation" width="45%">
  <img src="media/navigation.png" alt="RViz Visualization" width="45%">
  <br>
  <em>Left: Gazebo Simulation | Right: RViz Navigation View</em>
</p>

### Videos
- **Auto Mapping**: [Watch Video](media/auto_mapping.webm)
- **Auto Cleaning**: *(Coming Soon)*

## Features

- **Auto Mapping (Exploration)**: Autonomous frontier-based exploration to map unknown environments.
- **Auto Cleaning (Coverage)**: Intelligent room segmentation and Boustrophedon (zigzag) path planning for 100% coverage.
- **Autonomous Navigation**: Full Nav2 stack integration with AMCL localization.
- **SLAM Mapping**: Real-time mapping using SLAM Toolbox.
- **Dynamic Obstacle Avoidance**: Real-time costmap updates and collision prevention.
- **Gazebo Simulation**: Realistic physics simulation with Gazebo Harmonic.
- **RViz Visualization**: Real-time monitoring of frontiers, cleaning paths, and sensor data.

## Packages

### 1. r2d2_autonomy (NEW)
The brain of the operation.
- **`frontier_explorer.py`**: Logic for autonomous map exploration.
- **`coverage_planner.py`**: Logic for room segmentation and zigzag cleaning.
- **`getting_utils.py`**: CV tools for map analysis.
- **Launch Files**: `autonomy.launch.py` (Mapping), `cleaning.launch.py` (Cleaning).

### 2. r2d2_description
Robot URDF models, meshes, and visual configurations.
- Complete robot model with sensors (Lidar, Camera, IMU).
- Gazebo plugins for differential drive and sensors.

### 3. r2d2_gazebo
Gazebo simulation environment.
- World files (Home environment).
- Launch files for simulation startup.

### 4. r2d2_navigation
Complete navigation stack configuration.
- AMCL localization.
- SLAM Toolbox mapping.
- Nav2 parameters (Costmaps, Behavior Trees).

## Requirements

- **ROS 2**: Jazzy
- **Gazebo**: Harmonic
- **Nav2**: Navigation stack
- **SLAM Toolbox**: For mapping
- **OpenCV**: For map processing (`python3-opencv`)

## Installation

```bash
# 1. Clone repository
cd ~/dev_ws/src
git clone <your-repo-url>

# 2. Install dependencies
cd ~/dev_ws
rosdep install --from-paths src --ignore-src -r -y

# 3. Build packages
colcon build --packages-select r2d2_description r2d2_gazebo r2d2_navigation r2d2_autonomy

# 4. Source workspace
source install/setup.bash
```

## Usage

### Mode 1: Auto Mapping (Exploration)
Drop the robot into an unknown world and watch it build a map.

```bash
ros2 launch r2d2_autonomy autonomy.launch.py
```
*   **What happens**: Gazebo starts, SLAM starts, and the robot begins exploring frontiers automatically.
*   **Goal**: Wait until the entire house is mapped and the robot stops moving.

**Save the Map**:
Once exploration is complete, save the map for the cleaning phase:
```bash
ros2 run nav2_map_server map_saver_cli -f ~/dev_ws/src/R2-D2/r2d2_navigation/maps/my_map
```

### Mode 2: Auto Cleaning (Coverage)
Clean the mapped environment using a zigzag pattern.

```bash
ros2 launch r2d2_autonomy cleaning.launch.py
```
*   **What happens**: The robot loads the saved map (`my_map.yaml`), localizes itself, segments the map into rooms, and begins cleaning room-by-room.
*   **Visualization**: Open RViz to see the generated zigzag paths (Green lines) and the robot's progress.

### Manual Operation
If you want to just drive around or test navigation manually:

**Gazebo + Nav2**:
```bash
ros2 launch r2d2_navigation navigation.launch.py
```

## Robot Specifications

- **Type**: Differential Drive
- **Max Speed**: 0.8 m/s
- **Lidar**: 100 Hz, 10m Range
- **Compute**: Intelligent Frontier & Coverage Planner

## Project Structure

```
R2-D2/
├── r2d2_autonomy/        # Autonomy logic (Mapping & Cleaning)
├── r2d2_description/     # Robot models and URDF
├── r2d2_gazebo/          # Simulation worlds
└── r2d2_navigation/      # Nav2 & SLAM configs
```

## License
Apache-2.0

## Author
Ojas
