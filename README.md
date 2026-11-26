# R2-D2 Autonomous Cleaning Robot

A simulated differential-drive robot that explores indoor spaces, builds a LiDAR map, and follows a room-by-room cleaning route. Built with ROS 2 Jazzy, Nav2, Python, and Gazebo Harmonic.

**Square-room result:** 46/46 waypoints reached in two Gazebo runs. The result measures waypoint completion. Physical cleaning and floor-area coverage have yet to be measured.

![Generated square-room coverage plan showing green sweep rows and orange connectors](media/square_room_coverage.png)

## Run the square-room demo

Use Ubuntu 24.04 with ROS 2 Jazzy, Gazebo Harmonic, `colcon`, and an initialized `rosdep`.

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/dev_ws/src
cd ~/dev_ws/src
git clone https://github.com/Ojas-Thombare/R2-D2-Autonomous-Cleaning-Robot.git
cd ~/dev_ws
rosdep install --from-paths src/R2-D2-Autonomous-Cleaning-Robot --ignore-src -r -y
colcon build --packages-up-to r2d2_autonomy --symlink-install
source install/setup.bash
ros2 launch r2d2_autonomy cleaning.launch.py
```

In RViz, green lines show planned sweeps, orange lines show row connectors, and blue shows the active path. The executor prints the final count:

```text
Visited 46/46 cleaning waypoints; 0 had no Nav2 path
```

### RViz camera

Open **Views → Current View** and use **TopDownOrtho** with **Target Frame** set to **Fixed Frame**. Start with X = 0, Y = 0, and Scale = 55. Zoom out until all four walls fit. The side-by-side Gazebo and RViz layout shows the robot moving and the current path at the same time.

## How it works

| Stage | Implementation |
| --- | --- |
| Explore and map | An OpenCV frontier detector finds boundaries between free and unknown cells. Nav2 drives to selected frontiers while SLAM Toolbox builds the map. |
| Plan coverage | A Python planner segments the occupancy grid into room regions and alternates the direction of each sweep. |
| Localize and drive | AMCL localizes the robot. The square-room demo builds straight legs from fresh TF poses and follows them with Nav2 Regulated Pure Pursuit and collision checking. Other maps request paths from Nav2. |
| Handle interruptions | The square-room executor can cancel, wait for localization to settle, and replan the current leg. Retries are bounded. |

One failure took several runs to isolate. A path for the next sweep could start at a cached pose, leaving Nav2 with no usable points near the robot. The executor now waits for a fresh full TF chain. It also evaluates AMCL corrections at the robot's position so a heading correction does not inflate the measured position jump at distant corners.

## Validation

| Scenario | Result |
| --- | --- |
| Empty square room in Gazebo | 46/46 waypoints reached in two runs |
| Planned coverage pattern | 23 sweeps with 22 row connectors |
| Furnished rooms | Experimental |

To watch waypoint completion from a second sourced terminal, run `ros2 topic echo /cleaning_progress`. The percentage tracks waypoints reached. Measuring floor coverage requires the robot's recorded trajectory and cleaning footprint.

## Explore and test your own map

```bash
ros2 launch r2d2_autonomy autonomy.launch.py
```

![Frontier exploration in Gazebo and RViz](media/auto_mapping.gif)

Save the map from a second sourced terminal while mapping is running:

```bash
ros2 run nav2_map_server map_saver_cli -f "$PWD/r2d2_map"
```

Stop the mapping launch, then use the matching world, saved map, and initial pose:

```bash
ros2 launch r2d2_autonomy cleaning.launch.py world:=home.sdf map:="$PWD/r2d2_map.yaml"
```

The square room is the verified cleaning demo. Furnished-room cleaning remains experimental. Use `initial_pose_x`, `initial_pose_y`, and `initial_pose_yaw` if the saved map uses a different origin. Inspect `/cleaning_progress` for waypoint progress and run `ros2 run tf2_ros tf2_echo map base_footprint` to check localization.

Other launch entry points include `r2d2_description display.launch.py` for the robot model, `r2d2_navigation mapping.launch.py` for manual mapping, and `r2d2_navigation navigation.launch.py` for sending navigation goals in RViz.

## Source and credits

- [r2d2_autonomy](r2d2_autonomy) — exploration, room segmentation, coverage planning, and execution
- [r2d2_navigation](r2d2_navigation) — Nav2, AMCL, SLAM, and saved maps
- [r2d2_gazebo](r2d2_gazebo) and [r2d2_description](r2d2_description) — simulation worlds and robot model
- The square-room world comes from [Nova-Bot](https://github.com/Ojas-Thombare/nova-bot). The sweep pattern draws on [boustrophedon coverage planning](https://publications.ri.cmu.edu/coverage-path-planning-the-boustrophedon-decomposition).

If you try the demo, open an issue with your results or star the repository to follow its progress.

[Apache 2.0](LICENSE)
