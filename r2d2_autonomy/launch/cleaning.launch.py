#!/usr/bin/env python3
"""
cleaning.launch.py
──────────────────
Launches the full auto-cleaning stack:
  1. Gazebo simulation  (square_room.sdf + R2-D2)
  2. AMCL localisation  (square_room.yaml)
  3. Nav2 navigation    (Regulated Pure Pursuit controller)
  4. RViz               (cleaning.rviz)
  5. Coverage Executor  (room segmentation + boustrophedon execution)
                         delayed 20 s to let AMCL converge

Usage:
  ros2 launch r2d2_autonomy cleaning.launch.py
  ros2 launch r2d2_autonomy cleaning.launch.py world:=home.sdf map:=/absolute/path/to/home_static.yaml
"""

import os
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            TimerAction)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EqualsSubstitution, IfElseSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from nav2_common.launch import RewrittenYaml
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # ── Package paths ──────────────────────────────────────────────────────
    pkg_r2d2_gazebo     = get_package_share_directory('r2d2_gazebo')
    pkg_r2d2_navigation = get_package_share_directory('r2d2_navigation')
    pkg_r2d2_autonomy   = get_package_share_directory('r2d2_autonomy')
    pkg_nav2_bringup    = get_package_share_directory('nav2_bringup')

    # ── Launch arguments ───────────────────────────────────────────────────
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time', default_value='true',
        description='Use simulation clock')

    declare_world = DeclareLaunchArgument(
        'world', default_value='square_room.sdf',
        description='Gazebo world file')

    declare_use_rviz = DeclareLaunchArgument(
        'use_rviz', default_value='true',
        description='Launch RViz')

    declare_init_x = DeclareLaunchArgument(
        'initial_pose_x', default_value='2.5',
        description='Robot initial X in map frame')

    declare_init_y = DeclareLaunchArgument(
        'initial_pose_y', default_value='1.5',
        description='Robot initial Y in map frame')

    declare_init_yaw = DeclareLaunchArgument(
        'initial_pose_yaw', default_value='-1.5707',
        description='Robot initial yaw in map frame (radians)')

    declare_spawn_z = DeclareLaunchArgument(
        'spawn_z', default_value='0.15', description='Robot spawn height in Gazebo')
    declare_nav2_params = DeclareLaunchArgument(
        'nav2_params_file',
        default_value=os.path.join(pkg_r2d2_navigation, 'config', 'navigation.yaml'),
        description='Base Nav2 configuration before cleaning-specific overrides')
    declare_rviz_config = DeclareLaunchArgument(
        'rviz_config',
        default_value=os.path.join(pkg_r2d2_autonomy, 'rviz', 'cleaning.rviz'),
        description='Cleaning RViz configuration')
    declare_skip_on_failure = DeclareLaunchArgument(
        'skip_on_failure', default_value='false',
        description='Continue cleaning after a failed waypoint')
    square_room = EqualsSubstitution(LaunchConfiguration('world'), 'square_room.sdf')
    declare_square_map = DeclareLaunchArgument(
        'map', default_value=os.path.join(pkg_r2d2_navigation, 'maps', 'square_room.yaml'),
        description='Saved occupancy map YAML used by AMCL and coverage planning',
        condition=IfCondition(square_room))
    declare_other_map = DeclareLaunchArgument(
        'map', default_value=os.path.join(pkg_r2d2_navigation, 'maps', 'my_map.yaml'),
        description='Saved occupancy map YAML used by AMCL and coverage planning',
        condition=UnlessCondition(square_room))
    declare_waypoint_timeout = DeclareLaunchArgument(
        'waypoint_timeout_s', default_value='90.0',
        description='Maximum time in seconds to follow a path to a cleaning waypoint')
    map_yaml = LaunchConfiguration('map')

    use_sim_time    = LaunchConfiguration('use_sim_time')
    world           = LaunchConfiguration('world')
    use_rviz        = LaunchConfiguration('use_rviz')
    initial_pose_x  = LaunchConfiguration('initial_pose_x')
    initial_pose_y  = LaunchConfiguration('initial_pose_y')
    initial_pose_yaw = LaunchConfiguration('initial_pose_yaw')

    # ── 1. Gazebo simulation ────────────────────────────────────────────────
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_r2d2_gazebo, 'launch', 'gazebo.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'world':        world,
            'x': initial_pose_x,
            'y': initial_pose_y,
            'z': LaunchConfiguration('spawn_z'),
            'yaw': initial_pose_yaw,
            'use_rviz':     'false',       # we launch our own RViz
        }.items()
    )

    # ── 2. AMCL localisation (saved map) ───────────────────────────────────
    localization_params = RewrittenYaml(
        source_file=os.path.join(pkg_r2d2_navigation, 'config', 'amcl_localization.yaml'),
        param_rewrites={
            'amcl.ros__parameters.initial_pose.x': initial_pose_x,
            'amcl.ros__parameters.initial_pose.y': initial_pose_y,
            'amcl.ros__parameters.initial_pose.yaw': initial_pose_yaw,
        },
        convert_types=True,
    )

    localization_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup, 'launch', 'localization_launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file':  localization_params,
            'map':          map_yaml,
        }.items()
    )

    # ── 3. Nav2 navigation ─────────────────────────────────────────────────
    nav2_params = RewrittenYaml(
        source_file=LaunchConfiguration('nav2_params_file'),
        param_rewrites={
            'controller_server.ros__parameters.FollowPath.plugin':
                'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController',
            'controller_server.ros__parameters.FollowPath.desired_linear_vel': '0.18',
            'controller_server.ros__parameters.FollowPath.lookahead_dist': '0.30',
            'controller_server.ros__parameters.FollowPath.rotate_to_heading_angular_vel': '0.60',
            'controller_server.ros__parameters.FollowPath.min_approach_linear_velocity': '0.06',
            'controller_server.ros__parameters.FollowPath.use_collision_detection': 'true',
            'controller_server.ros__parameters.FollowPath.use_rotate_to_heading': 'true',
            # Recheck XY after AMCL shifts the pose near an endpoint.
            'controller_server.ros__parameters.FollowPath.stateful': 'false',
            'controller_server.ros__parameters.general_goal_checker.plugin':
                'nav2_controller::PositionGoalChecker',
            'controller_server.ros__parameters.progress_checker.plugin':
                'nav2_controller::PoseProgressChecker',
            'controller_server.ros__parameters.progress_checker.required_movement_angle': '0.15',
            'controller_server.ros__parameters.FollowPath.xy_goal_tolerance': '0.12',
            'controller_server.ros__parameters.general_goal_checker.xy_goal_tolerance': '0.12',
            'controller_server.ros__parameters.progress_checker.required_movement_radius': '0.12',
            'planner_server.ros__parameters.GridBased.tolerance': '0.0',
            'planner_server.ros__parameters.GridBased.allow_unknown': 'false',
            'planner_server.ros__parameters.GridBased.use_final_approach_orientation': 'true',
            'local_costmap.local_costmap.ros__parameters.robot_radius': '0.25',
            'global_costmap.global_costmap.ros__parameters.robot_radius': '0.25',
        },
        convert_types=True,
    )

    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup, 'launch', 'navigation_launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file':  nav2_params,
        }.items()
    )

    # ── 4. RViz ────────────────────────────────────────────────────────────
    rviz_config = LaunchConfiguration('rviz_config')

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_rviz),
        output='screen',
    )

    # ── 5. Coverage Executor — delayed 20 s ────────────────────────────────
    coverage_executor_node = Node(
        package='r2d2_autonomy',
        executable='coverage_executor',
        output='screen',
        parameters=[{
            'use_sim_time':       use_sim_time,
            'map':               ParameterValue(map_yaml, value_type=str),
            'initial_pose_x':     ParameterValue(initial_pose_x, value_type=float),
            'initial_pose_y':     ParameterValue(initial_pose_y, value_type=float),
            'initial_pose_yaw':   ParameterValue(initial_pose_yaw, value_type=float),
            'coverage_width_m':   0.35,
            # Leave extra room at the strip ends for turns near the square walls.
            'robot_radius_m':     ParameterValue(
                IfElseSubstitution(square_room, '0.65', '0.45'), value_type=float),
            'doorway_width_m':    0.70,
            'waypoint_timeout_s': ParameterValue(
                LaunchConfiguration('waypoint_timeout_s'), value_type=float),
            'square_room_straight_paths': ParameterValue(
                IfElseSubstitution(square_room,
                    EqualsSubstitution(map_yaml, os.path.join(
                        pkg_r2d2_navigation, 'maps', 'square_room.yaml')),
                    'false'), value_type=bool),
            'skip_on_failure':    ParameterValue(
                LaunchConfiguration('skip_on_failure'), value_type=bool),
        }]
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_world,
        declare_use_rviz,
        declare_init_x,
        declare_init_y,
        declare_init_yaw,
        declare_spawn_z,
        declare_nav2_params,
        declare_rviz_config,
        declare_skip_on_failure,
        declare_square_map,
        declare_other_map,
        declare_waypoint_timeout,

        GroupAction(actions=[gazebo_launch]),
        localization_launch,
        navigation_launch,
        rviz_node,

        # Wait for Gazebo + AMCL + Nav2 to fully initialise
        TimerAction(period=20.0, actions=[coverage_executor_node]),
    ])
