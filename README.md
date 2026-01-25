# R2-D2 Autonomous Cleaning & Exploration Robot

![ROS 2](https://img.shields.io/badge/ROS2-Jazzy-22314E?style=for-the-badge&logo=ros&logoColor=white)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-FF6D00?style=for-the-badge&logo=gazebo&logoColor=white)
![Python](https://img.shields.io/badge/Python-3.10+-3776AB?style=for-the-badge&logo=python&logoColor=white)
![License](https://img.shields.io/badge/License-Apache%202.0-green?style=for-the-badge)

A robust **ROS 2** autonomous mobile robot framework capable of self-exploration (**Mapping**) and complete floor coverage (**Cleaning**) using Gazebo and the Nav2 stack.

---

## 📸 Demo

<p align="center">
  <img src="media/gazebo.png" alt="Gazebo Simulation" width="48%">
  &nbsp; &nbsp;
  <img src="media/navigation.png" alt="RViz Visualization" width="48%">
</p>
<p align="center">
  <em>Left: Realistic Home Environment in Gazebo | Right: Real-time Navigation & Mapping in RViz</em>
</p>

### 🎥 Video Showcases
| **Auto Mapping (Frontier Exploration)** | **Auto Cleaning (Coming Soon)** |
|:---:|:---:|
| <img src="media/auto_mapping.gif" width="100%"> | *Stay tuned for the coverage demo!* |
| *Robot autonomously discovers the map* | *Systematic room-by-room cleaning* |

### 🖼️ System Views
| **SLAM Mapping Process** | **Full RViz Visualization** |
|:---:|:---:|
| <img src="media/mapping.png" width="100%"> | <img src="media/rviz.png" width="100%"> |
| *Real-time map generation using SLAM Toolbox* | *Comprehensive sensor & state visualization* |

---

## 📑 Table of Contents
- [Features](#-features)
- [Architecture](#-architecture)
- [Prerequisites](#-prerequisites)
- [Installation](#-installation)
- [Usage Guide](#-usage-guide)
  - [Auto Mapping](#1-auto-mapping-exploration)
  - [Auto Cleaning](#2-auto-cleaning-coverage)
  - [Manual Control](#3-manual-control)
- [Project Structure](#-project-structure)
- [Robot Specs](#-robot-specification)

---

## 🚀 Features

*   **🔍 Autonomous Exploration**: Uses frontier-based path planning to automatically discover and map unknown environments.
*   **🧹 Intelligent Coverage**: Segments the map into rooms and generates "Zigzag" (Boustrophedon) paths for 100% floor cleaning.
*   **🗺️ SLAM Mapping**: Real-time simultaneous localization and mapping using `slam_toolbox`.
*   **🧭 Advanced Navigation**: Full integration with the **Nav2** stack, including `amcl` and specialized behavior trees.
*   **👀 Perception**: Synthetic sensor suite including **Lidar (100Hz)**, **Camera**, and **IMU**.
*   **🎮 Simulation**: Realistic physics and world modeling in **Gazebo Harmonic**.

---

## 🏗 Architecture

The project is modularized into four key packages:

| Package | Description |
| :--- | :--- |
| **`r2d2_autonomy`** | **The Brains.** Contains the logic for Frontier Exploration and Coverage Planning. |
| **`r2d2_navigation`** | **The Legs.** Configures the Nav2 stack, SLAM, and costmaps. |
| **`r2d2_description`** | **The Body.** URDF models, meshes, and sensor plugins. |
| **`r2d2_gazebo`** | **The World.** Simulation environments and world files. |

---

## 🛠 Prerequisites

Ensure you have the following installed on your Ubuntu 24.04 system:

*   **ROS 2 PI (Jazzy Jalisco)**
*   **Gazebo Harmonic**
*   **Nav2 Stack**: `sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup`
*   **SLAM Toolbox**: `sudo apt install ros-jazzy-slam-toolbox`
*   **OpenCV**: `sudo apt install python3-opencv`

---

## 📥 Installation

1.  **Create a Workspace**
    ```bash
    mkdir -p ~/dev_ws/src
    cd ~/dev_ws/src
    ```

2.  **Clone the Repository**
    ```bash
    git clone <your-repo-url>
    ```

3.  **Install Dependencies**
    ```bash
    cd ~/dev_ws
    rosdep install --from-paths src --ignore-src -r -y
    ```

4.  **Build the Project**
    ```bash
    colcon build --packages-select r2d2_description r2d2_gazebo r2d2_navigation r2d2_autonomy
    ```

5.  **Source the Environment**
    ```bash
    source install/setup.bash
    ```

---

## 🎮 Usage Guide

### 1. Auto Mapping (Exploration)
Drop the robot into the unknown. It will scan, move, and map continuously until the area is fully explored.

```bash
ros2 launch r2d2_autonomy autonomy.launch.py
```
> **Tip**: Once the map is complete, save it using:
> ```bash
> ros2 run nav2_map_server map_saver_cli -f ~/dev_ws/src/R2-D2/r2d2_navigation/maps/my_map
> ```

### 2. Auto Cleaning (Coverage)
Use the saved map to perform a cleaning run. The robot identifies rooms and cleans them one by one.

```bash
ros2 launch r2d2_autonomy cleaning.launch.py
```

### 3. Manual Control
Just want to drive? Launch the standard navigation stack.
```bash
ros2 launch r2d2_navigation navigation.launch.py
```

---

## 🤖 Robot Specification

| Component | Spec | Note |
| :--- | :--- | :--- |
| **Drive Type** | Differential Drive | Two main wheels + caster |
| **Max Speed** | 0.8 m/s | Configurable in `navigation.yaml` |
| **Lidar** | 360° | 100Hz update, 10m range |
| **IMU** | 6-DOF | 50Hz update rate |
| **Camera** | VGA | 640x480 @ 20fps |

---

## 📂 Project Structure

```bash
R2-D2/
├── media/                  # Screenshots and demo videos
├── r2d2_autonomy/          # [CORE] Autonomy Logic
│   ├── coverage_planner.py # Room cleaning node
│   └── frontier_explorer.py# Map exploration node
├── r2d2_description/       # Robot Visuals (URDF/Meshes)
├── r2d2_gazebo/            # Simulation Worlds
└── r2d2_navigation/        # Nav2 Configuration
```

---

## 📄 License
This project is licensed under the **Apache-2.0 License**.

## 👨‍💻 Author
**Ojas**

---

*Built with ❤️ using ROS 2 Jazzy and Gazebo Harmonic.*
