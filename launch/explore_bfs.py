from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

from launch_ros.actions import Node

import os
from ament_index_python.packages import get_package_share_directory

from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    ms200_scan_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
         get_package_share_directory('oradar_lidar'), 'launch'),
         '/ms200_scan.launch.py'])
      )

    # yahboomcar_bringup_launch.py  rtabmap_bringup_launch.py
    bringup_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
        get_package_share_directory('yahboomcar_bringup'), 'launch'),
        '/yahboomcar_bringup_launch.py'])
    )
    
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    slam_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([nav2_bringup_dir, '/launch', '/slam_launch.py']),
        launch_arguments={'use_sim_time': use_sim_time}.items())
    
    navigation_node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([nav2_bringup_dir, '/launch', '/navigation_launch.py']),
        launch_arguments={'use_sim_time': use_sim_time}.items())

    min_frontier_size = LaunchConfiguration('min_frontier_size', default='0.5')    
    explore_node = Node(
            package='explore_ros2',
            executable='explorer',
            name='explorer_node',
            parameters=[
                {"potential_scale": 1e-3},
                {"gain_scale": 1.0},
                {"min_frontier_size": 0.5},
                {"orientation_scale": 0.0},
                {"progress_timeout": 30},
                {"visualize": False}
            ]
        )

    launch_description = LaunchDescription([
        ms200_scan_node,
        bringup_node,
        slam_node,
        navigation_node,
        explore_node
        ]) 
    return launch_description