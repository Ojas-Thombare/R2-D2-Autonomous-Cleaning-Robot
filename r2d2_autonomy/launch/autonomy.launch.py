import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Package Directories
    pkg_r2d2_gazebo = get_package_share_directory('r2d2_gazebo')
    pkg_r2d2_navigation = get_package_share_directory('r2d2_navigation')
    pkg_slam_toolbox = get_package_share_directory('slam_toolbox')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')
    
    # Arguments
    use_sim_time = LaunchConfiguration('use_sim_time')
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true'
    )

    # 1. Simulation (Gazebo + Robot)
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_r2d2_gazebo, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time, 'rviz': 'false'}.items() # Disable Sim RViz, we use Nav RViz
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
    nav2_params_file = os.path.join(pkg_r2d2_navigation, 'config', 'navigation.yaml')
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
    rviz_config = os.path.join(pkg_r2d2_navigation, 'rviz', 'navigation.rviz') # Use Navigation config for now
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen'
    )

    return LaunchDescription([
        declare_use_sim_time,
        gazebo_launch,
        slam_launch,
        nav2_launch,
        rviz_node
    ])
