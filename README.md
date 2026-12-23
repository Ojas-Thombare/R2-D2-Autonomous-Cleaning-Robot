# R2-D2 — Autonomous Cleaning Robot

**ROS 2 Jazzy · Gazebo Harmonic · Nav2 · SLAM Toolbox · Python**

R2-D2 is an autonomous differential-drive cleaning-robot simulation. It explores indoor environments, builds an occupancy map, segments the map into rooms, generates systematic sweep paths, and executes them through Nav2.

**Original 3D robot design:** The entire robot model was designed and modelled from scratch in Blender by [Ojas Thombare](https://github.com/Ojas-Thombare), including the body, mechanical components, sensor housings and sensor placement. It is not a modification of another creator's robot model. See [model attribution](r2d2_description/meshes/ATTRIBUTION.md) for reuse and credit information.

![R2-D2 robot simulated in Gazebo](media/gazebo.png)

## Demonstrated result

| Metric | Square-room benchmark |
| --- | --- |
| Cleaning waypoints reached | **46 / 46** |
| Successful repeat runs | **2** |
| Sweep strips / connecting legs | 23 / 22 |
| Waypoints reported without a Nav2 path | 0 |
| Map resolution | 0.05 m/cell |
| Nominal sweep spacing | 0.35 m |

The two recorded Gazebo runs completed all 46 planned waypoints. This measures **waypoint completion**, not physically cleaned floor area. The furnished-home and ultrasonic experiments were developed later and still require regression testing with the current robot configuration.

![Square-room coverage plan: green sweep rows and orange connecting legs](media/square_room_coverage.png)

## Features

- Autonomous frontier exploration with information, distance, heading and revisit scoring.
- LiDAR occupancy mapping with SLAM Toolbox; saved-map localization with AMCL.
- Room segmentation using OpenCV morphology and connected components.
- Boustrophedon (alternating sweep) coverage planning and nearest-neighbour room ordering.
- Nav2 path following, collision checking, bounded recovery and localization-jump handling.
- Simulated LiDAR, ultrasonic range sensors, IMU, odometry and RGB camera.
- RViz visualization of frontiers, planned coverage, room markers and navigation progress.

## System architecture

```mermaid
flowchart TD
    SIM["Gazebo · differential-drive robot"] --> BRIDGE["ros_gz_bridge · ROS 2 topics"]
    BRIDGE --> SLAM["LiDAR + odometry · SLAM Toolbox"]
    SLAM --> GRID["Occupancy map"]
    GRID --> EXP["Frontier explorer"]
    GRID --> SAVE["Saved PGM / YAML"]
    SAVE --> SEG["Room segmentation"]
    SEG --> CPP["Boustrophedon coverage planner"]
    CPP --> EXEC["Coverage executor"]
    SAVE --> AMCL["AMCL localization"]
    BRIDGE --> AMCL
    BRIDGE --> COST["Nav2 costmaps"]
    EXP --> NAV["Nav2 planning and control"]
    EXEC --> NAV
    AMCL --> NAV
    COST --> NAV
    NAV --> CMD["Velocity commands"]
    CMD --> SIM
```

Mapping and cleaning are separate operating modes. During exploration, SLAM supplies the map-to-odometry transform. During cleaning, AMCL localizes against a saved map.

| Package | Responsibility |
| --- | --- |
| [r2d2_description](r2d2_description) | Xacro / URDF, robot meshes, sensors and joint definitions |
| [r2d2_gazebo](r2d2_gazebo) | Gazebo worlds, spawning, ros_gz bridges and ultrasonic normalization |
| [r2d2_navigation](r2d2_navigation) | Nav2, SLAM Toolbox, AMCL, maps and RViz configurations |
| [r2d2_autonomy](r2d2_autonomy) | Frontier exploration, room segmentation, sweep planning and execution |

## Getting started

### Prerequisites

- Ubuntu 24.04
- ROS 2 Jazzy and Gazebo Harmonic
- `colcon`, `rosdep` (initialized), and Git

Install the [ROS 2 Jazzy desktop distribution](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) before building.

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/dev_ws/src
cd ~/dev_ws/src
git clone https://github.com/Ojas-Thombare/R2-D2-Autonomous-Cleaning-Robot.git
cd ~/dev_ws
rosdep install --from-paths src/R2-D2-Autonomous-Cleaning-Robot --ignore-src -r -y
colcon build --packages-up-to r2d2_autonomy --symlink-install
source install/setup.bash
```

### 1. Reproduce the square-room cleaning benchmark

```bash
ros2 launch r2d2_autonomy cleaning.launch.py
```

The launch uses the bundled square-room world and occupancy map. It starts Gazebo, AMCL, Nav2, RViz and the coverage executor.

In RViz, green lines show planned sweeps, orange lines show connectors, and blue shows the active path. From another terminal with the workspace sourced:

```bash
ros2 topic echo /cleaning_progress
```

Recorded benchmark output:

```text
Visited 46/46 cleaning waypoints; 0 had no Nav2 path
```

For a top-down view, choose **Views → Current View → TopDownOrtho** with the target frame set to **Fixed Frame**. Use X = 0, Y = 0, Scale = 55 as a starting point.

### 2. Autonomous mapping

```bash
ros2 launch r2d2_autonomy autonomy.launch.py known_free_goals:=true
```

![Autonomous frontier exploration in Gazebo and RViz](media/auto_mapping.gif)

Colored frontier markers show candidate exploration areas. The robot uses Nav2 to reach them and SLAM Toolbox to update the occupancy grid. Stagnation recovery searches for alternate frontiers. An exhausted frontier search does not guarantee complete environmental coverage.

Save a map from a second sourced terminal while SLAM is still running:

```bash
ros2 run nav2_map_server map_saver_cli -f "$PWD/r2d2_map"
```

### 3. Test coverage on a saved map

Stop the mapping simulation first. Use the same world, the saved map, and a matching initial pose.

```bash
ros2 launch r2d2_autonomy cleaning.launch.py \
  world:=home.sdf map:="$PWD/r2d2_map.yaml"
```

Set `initial_pose_x`, `initial_pose_y` and `initial_pose_yaw` as needed for your map. Custom worlds also support `spawn_z`, `nav2_params_file` and `rviz_config`. Furnished-room cleaning is experimental.

### Other launch options

| Command | Purpose |
| --- | --- |
| `ros2 launch r2d2_description display.launch.py` | Inspect robot model in RViz |
| `ros2 launch r2d2_navigation mapping.launch.py` | Manual mapping |
| `ros2 launch r2d2_navigation navigation.launch.py` | Send navigation goals |
| `ros2 launch r2d2_autonomy autonomy.launch.py --show-args` | Display mapping options |
| `ros2 launch r2d2_autonomy cleaning.launch.py --show-args` | Display cleaning options |

## Navigation and coverage internals

### Autonomous exploration

The frontier explorer finds boundaries between observed free space and unknown cells using OpenCV. It ranks candidates using size (estimated information), distance, heading and recent goals. Known-free goal mode checks observations in free space and asks Nav2 to validate paths.

### Systematic cleaning

The room segmenter erodes a free-space mask to separate rooms at narrow openings, labels connected regions and restores their free-space extent. The planner generates alternating sweep strips along the dominant room axis, with an inward clearance margin. The executor orders rooms and sends the waypoints through Nav2.

The square-room mode follows straight legs computed from a fresh TF pose, with Regulated Pure Pursuit and collision checking. For other maps, the executor requests Nav2 paths. If a leg fails, it can request a new path; localization corrections are monitored and retries are bounded. The waypoint progress percentage is distinct from actual floor coverage.

### Experimental ultrasonic fusion

Both global and local costmaps can mark obstacles sensed by the two low-mounted ultrasonic Range topics. Their readings update a dedicated range layer before inflation, preserving the raw SLAM occupancy map. A normalizer handles simulated no-return values.

```bash
ros2 topic echo /left_ultrasonic --once
ros2 topic echo /right_ultrasonic --once
ros2 param get /local_costmap/local_costmap ultrasonic_layer.enabled
ros2 param get /global_costmap/global_costmap ultrasonic_layer.enabled
```

The sensors are simulated using short-range GPU LiDAR rays. This approximates proximity sensing without modelling acoustic reflection. Dynamic obstacle memory may be cleared by costmap resets, and missing ultrasonic observations do not currently block LiDAR-only navigation.

## Diagnostics and tests

| Topic / command | What to inspect |
| --- | --- |
| `/scan` | LiDAR ranges |
| `/left_ultrasonic`, `/right_ultrasonic` | Low-height obstacle readings |
| `/map` | Raw SLAM or saved occupancy map |
| `/frontiers`, `/exploration_progress` | Exploration markers and progress |
| `/global_costmap/costmap`, `/local_costmap/costmap` | Navigation obstacle costs |
| `/coverage_path`, `/room_markers` | Planned cleaning route and segmentation |
| `/cleaning_progress` | Completed waypoint progress |
| `ros2 run tf2_ros tf2_echo map base_footprint` | Localization transform |

Run the offline coverage-planning regression tests from this repository root:

```bash
PYTHONPATH=r2d2_autonomy python3 -m pytest -q r2d2_autonomy/test
```

## Current limitations and next steps

- Validate the recent model and ultrasonic changes against the original 46-waypoint benchmark.
- Improve exploration and doorway handling in furnished environments.
- Measure unique floor area swept, overlapping passes, path length and elapsed time.
- Validate simulated sensor behavior before attempting physical hardware deployment.

## Credits and license

### Author and attribution

**Ojas Thombare** — original robot designer, 3D modeller, sensor integration and ROS 2 software developer.

The complete robot model is Ojas Thombare's original work, independently designed and modelled in Blender from scratch. This includes the front and rear body, mechanical components, LiDAR mounting, ultrasonic sensors and front camera placement. The robot model was not copied or adapted from another creator's 3D robot asset. Separate simulation environment and furniture assets retain their respective credits and licenses.

When you redistribute the project code or robot model (including modified versions), retain the applicable license and attribution notices in accordance with their terms. Please also credit the project and link to this repository in public demonstrations, videos, documentation, research and derivative projects that use the model or code.

Suggested credit:

> R2-D2 Autonomous Cleaning Robot — original 3D robot design, Blender model and ROS 2 development by Ojas Thombare. Source: https://github.com/Ojas-Thombare/R2-D2-Autonomous-Cleaning-Robot

For collaboration, model reuse questions, or permission requests outside the existing license terms, contact [Ojas Thombare on GitHub](https://github.com/Ojas-Thombare) or open an issue in this repository. No prior contact is required for uses already permitted by the applicable licenses.

See [NOTICE](NOTICE) and the [robot model attribution file](r2d2_description/meshes/ATTRIBUTION.md).

### Third-party credits

- Square-room world adapted from [Nova-Bot](https://github.com/Ojas-Thombare/nova-bot).
- Coverage planning inspired by [boustrophedon decomposition](https://publications.ri.cmu.edu/coverage-path-planning-the-boustrophedon-decomposition).
- Third-party furniture assets retain their original authorship and licensing. See the individual `model.config` files in [r2d2_gazebo/models](r2d2_gazebo/models); some assets carry CC BY or CC BY-NC terms.

The project source code remains distributed under [Apache License 2.0](LICENSE), subject to the separate licenses of third-party assets. These attribution notices do not change the rights granted by the existing license.
