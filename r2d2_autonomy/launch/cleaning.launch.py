import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    # Directories
    nav_pkg = get_package_share_directory('r2d2_navigation')
    gazebo_pkg = get_package_share_directory('r2d2_gazebo')
    autonomy_pkg = get_package_share_directory('r2d2_autonomy')
    
    # Map File (Default)
    default_map = os.path.join(nav_pkg, 'maps', 'my_map.yaml')
    
    # Launch Args
    map_yaml_file = LaunchConfiguration('map')
    
    map_arg = DeclareLaunchArgument(
        'map',
        default_value=default_map,
        description='Full path to map yaml file to load'
    )

    # 1. Gazebo Simulation
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_pkg, 'launch', 'gazebo.launch.py'))
    )

    # 2. Navigation (Static Map Mode -> Slam=False)
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    
    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_bringup_dir, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'map': map_yaml_file,
            'slam': 'False',
            'params_file': os.path.join(nav_pkg, 'config', 'navigation.yaml'),
        }.items()
    )

    # 3. RViz (Cleaning Config)
    rviz_config = os.path.join(autonomy_pkg, 'rviz', 'cleaning.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        output='screen'
    )

    # 4. Coverage Planner (The Logic)
    planner_node = Node(
        package='r2d2_autonomy',
        executable='coverage_planner',
        name='coverage_planner',
        output='screen'
    )

    return LaunchDescription([
        map_arg,
        gazebo_launch,
        navigation_launch,
        rviz_node,
        planner_node
    ])
