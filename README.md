# R2-D2 Autonomous Cleaning Robot

<p align="center">
  <img src="media/gazebo.png" alt="R2-D2 in Gazebo" width="45%">
  <img src="media/rviz.png" alt="R2-D2 in RViz" width="45%">
</p>

R2-D2 is an advanced differential drive cleaning robot designed for autonomous navigation, SLAM mapping, localization, and intelligent path planning. Built on ROS 2 Jazzy with Gazebo Harmonic simulation, this robot features lidar-based SLAM, real-time obstacle avoidance, and full Nav2 integration for autonomous operation in complex indoor environments.

## 🌟 Features

- **Autonomous Navigation**: Full Nav2 stack integration with dynamic obstacle avoidance
- **SLAM Mapping**: Real-time map building using SLAM Toolbox
- **AMCL Localization**: Adaptive Monte Carlo Localization for precise pose estimation
- **Frontier Exploration**: Autonomous exploration of unknown environments
- **Coverage Planning**: Systematic area cleaning with boustrophedon path planning
- **Sensor Suite**: 360° lidar (100 Hz), RGB camera, IMU, and ultrasonic sensors
- **Cleaning Mechanism**: Dual rotating brushes for floor cleaning
- **High Performance**: 1.0 m/s max speed, optimized for fast navigation
- **Gazebo Simulation**: Realistic home environment with furniture and obstacles

## 📦 Packages

### r2d2_description
Robot URDF/Xacro model with complete sensor suite and visual meshes.
- Differential drive base with caster wheel
- 360° lidar sensor (100 Hz update rate)
- RGB camera with image bridge
- IMU sensor for orientation
- Dual cleaning brushes
- Ultrasonic sensors for close-range detection

### r2d2_gazebo
Gazebo Harmonic simulation environment with home world.
- Custom home world with kitchen, bedroom, and living room
- Furniture models (sofa, bed, tables, cabinets, etc.)
- Gazebo bridge for sensor data and robot control
- RViz integration for visualization

### r2d2_navigation
Complete Nav2 navigation stack with optimized parameters.
- **Mapping**: SLAM Toolbox for real-time map building
- **Localization**: AMCL for robot pose estimation
- **Navigation**: Nav2 with DWB controller and obstacle avoidance
- **EKF**: Sensor fusion for improved odometry

### r2d2_autonomy
Autonomous behaviors for exploration and cleaning.
- **Frontier Explorer**: Autonomous exploration of unknown areas
- **Coverage Planner**: Boustrophedon pattern for complete area coverage
- **Grid Utils**: Grid-based planning utilities

## 🛠️ Requirements

- **ROS 2**: Jazzy Jalisco
- **Gazebo**: Harmonic
- **Operating System**: Ubuntu 24.04
- **Dependencies**:
  - `ros-jazzy-navigation2`
  - `ros-jazzy-nav2-bringup`
  - `ros-jazzy-slam-toolbox`
  - `ros-jazzy-ros-gz-sim`
  - `ros-jazzy-ros-gz-bridge`
  - `ros-jazzy-robot-localization`
  - `ros-jazzy-interactive-marker-twist-server`
  - `ros-jazzy-rviz2`
  - `python3-numpy`
  - `python3-opencv`

## 📥 Installation

```bash
# Create workspace
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src

# Clone repository
git clone https://github.com/Ojas-Thombare/R2-D2-Autonomous-Cleaning-Robot.git
cd ..

# Install dependencies
rosdep install --from-paths src --ignore-src -r -y

# Build workspace
colcon build --symlink-install

# Source workspace
source install/setup.bash
```

## 🚀 Usage

### 1. Gazebo Simulation
Launch the robot in Gazebo simulation:
```bash
ros2 launch r2d2_gazebo gazebo.launch.py
```

Optional parameters:
```bash
ros2 launch r2d2_gazebo gazebo.launch.py world:=home.sdf x:=2.5 y:=1.5 yaw:=-1.5707
```

### 2. SLAM Mapping
Create a map of the environment:
```bash
# Launch mapping with RViz
ros2 launch r2d2_navigation mapping.launch.py

# Drive robot with keyboard (in new terminal)
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# Save map when done
ros2 run nav2_map_server map_saver_cli -f ~/maps/my_map
```

### 3. Autonomous Navigation
Navigate autonomously using the saved map:
```bash
ros2 launch r2d2_navigation navigation.launch.py
```
Use RViz to set navigation goals with "2D Goal Pose" tool.

### 4. Localization Only
Localize robot on existing map:
```bash
ros2 launch r2d2_navigation localization.launch.py
```

### 5. Autonomous Exploration
Explore unknown environment automatically:
```bash
# Start Gazebo
ros2 launch r2d2_gazebo gazebo.launch.py

# Start mapping (in new terminal)
ros2 launch r2d2_navigation mapping.launch.py

# Start frontier explorer (in new terminal)
ros2 run r2d2_autonomy frontier_explorer
```

### 6. Coverage Cleaning
Systematic area cleaning:
```bash
# Launch cleaning mode
ros2 launch r2d2_autonomy cleaning.launch.py
```

## 📊 Performance

- **Max Linear Velocity**: 1.0 m/s
- **Max Angular Velocity**: 1.5 rad/s
- **Navigation Speed**: 0.8 m/s
- **Lidar Update Rate**: 100 Hz
- **Lidar Range**: 0.12m - 10.0m, 360 samples
- **Odometry Frequency**: 50 Hz

## 🎮 Keyboard Teleop Controls

```
Moving around:
   u    i    o
   j    k    l
   m    ,    .

q/z : increase/decrease max speeds by 10%
w/x : increase/decrease only linear speed by 10%
e/c : increase/decrease only angular speed by 10%
```

## 📁 Project Structure

```
R2-D2/
├── r2d2_description/      # Robot URDF models and meshes
│   ├── urdf/              # URDF/Xacro files
│   ├── meshes/            # 3D models (visual & collision)
│   ├── rviz/              # RViz configurations
│   └── launch/            # Display launch files
├── r2d2_gazebo/           # Gazebo simulation
│   ├── worlds/            # SDF world files
│   ├── models/            # Custom Gazebo models
│   └── launch/            # Gazebo launch files
├── r2d2_navigation/       # Navigation stack
│   ├── config/            # Nav2 & SLAM parameters
│   ├── maps/              # Saved maps
│   ├── rviz/              # Navigation RViz configs
│   └── launch/            # Navigation launch files
├── r2d2_autonomy/         # Autonomous behaviors
│   ├── r2d2_autonomy/     # Python modules
│   ├── rviz/              # Autonomy RViz configs
│   └── launch/            # Autonomy launch files
└── media/                 # Documentation images/videos
```

## 🔧 Configuration Files

- **AMCL Localization**: `r2d2_navigation/config/amcl_localization.yaml`
- **Navigation**: `r2d2_navigation/config/navigation.yaml`
- **SLAM Toolbox**: `r2d2_navigation/config/slam_toolbox_mapping.yaml`
- **EKF**: `r2d2_navigation/config/ekf.yaml`

## 🐛 Troubleshooting

**Robot not visible in RViz:**
- Check TF tree: `ros2 run tf2_tools view_frames`
- Verify all nodes running: `ros2 node list`

**Navigation not working:**
- Ensure initial pose is set in RViz (2D Pose Estimate)
- Check AMCL particle cloud is visible
- Verify map is loaded: `ros2 topic echo /map --once`

**Lidar not showing:**
- Check scan topic: `ros2 topic echo /scan --once`
- Verify lidar link in TF tree

## 🤝 Contributing

Contributions are welcome! Please feel free to submit pull requests or open issues.

## 📄 License

This project is licensed under the Apache License 2.0 - see the LICENSE file for details.

## 👨‍💻 Author

**Ojas Thombare**

## 🙏 Acknowledgments

- ROS 2 Navigation Stack (Nav2)
- SLAM Toolbox
- Gazebo Simulator
- Open Robotics
