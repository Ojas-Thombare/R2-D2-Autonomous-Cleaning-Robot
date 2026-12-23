import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Package Directories
    pkg_r2d2_gazebo = get_package_share_directory('r2d2_gazebo')
    pkg_r2d2_navigation = get_package_share_directory('r2d2_navigation')
    pkg_r2d2_autonomy = get_package_share_directory('r2d2_autonomy')
    pkg_slam_toolbox = get_package_share_directory('slam_toolbox')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')

    # Arguments
    use_sim_time = LaunchConfiguration('use_sim_time')
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )

    use_rviz = LaunchConfiguration('use_rviz')
    declare_use_rviz = DeclareLaunchArgument('use_rviz', default_value='true')

    world = LaunchConfiguration('world')
    declare_world = DeclareLaunchArgument(
        'world',
        default_value='home.sdf',
        description='World file name e.g. home.sdf or empty.sdf'
    )

    # Keep the original defaults for the existing demo worlds.
    spawn_defaults = {'x': '2.5', 'y': '1.5', 'z': '0.15', 'yaw': '-1.5707'}
    spawn_args = [DeclareLaunchArgument(key, default_value=value)
                  for key, value in spawn_defaults.items()]
    declare_nav2_params = DeclareLaunchArgument(
        'nav2_params_file',
        default_value=os.path.join(pkg_r2d2_navigation, 'config', 'navigation.yaml'),
        description='Navigation configuration for the selected world'
    )

    # 1. Simulation (Gazebo + Robot)
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_r2d2_gazebo, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'world': world,
            'use_rviz': 'false',
            **{key: LaunchConfiguration(key) for key in spawn_defaults}
        }.items()
    )

    # 2. SLAM Toolbox (Mapping + Localization)
    slam_params_file = os.path.join(pkg_r2d2_navigation, 'config', 'slam_toolbox_mapping.yaml')
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_slam_toolbox, 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': slam_params_file
        }.items()
    )

    # 3. Navigation2 (Path Planning, Control) - No AMCL/MapServer
    nav2_params_file = LaunchConfiguration('nav2_params_file')
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup, 'launch', 'navigation_launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': nav2_params_file
        }.items()
    )

    # 4. Visualization (RViz)
    declare_rviz_config = DeclareLaunchArgument(
        'rviz_config',
        default_value=os.path.join(pkg_r2d2_navigation, 'rviz', 'navigation.rviz'),
        description='RViz display and camera configuration'
    )
    rviz_config = LaunchConfiguration('rviz_config')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        condition=IfCondition(use_rviz),
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    declare_known_free_goals = DeclareLaunchArgument('known_free_goals', default_value='false')
    # 5. Frontier Explorer — delayed 15 s to let Nav2 + SLAM fully initialise
    frontier_explorer_node = Node(
        package='r2d2_autonomy',
        executable='frontier_explorer',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'known_free_goals': ParameterValue(LaunchConfiguration('known_free_goals'), value_type=bool),
            'completion_threshold': 0.05,
            'stagnation_limit': 8,
            'navigation_timeout_s': 60.0,
        }]
    )

    return LaunchDescription([
        declare_use_sim_time,
        declare_world,
        declare_known_free_goals,
        declare_use_rviz,
        declare_rviz_config,
        *spawn_args,
        declare_nav2_params,
        GroupAction(actions=[gazebo_launch]),
        slam_launch,
        nav2_launch,
        rviz_node,
        # Delay startup; the explorer also waits for Nav2 and map data.
        TimerAction(period=15.0, actions=[frontier_explorer_node]),
    ])
