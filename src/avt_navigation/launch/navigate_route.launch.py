"""Drive the campus route autonomously on the SAVED map with Nav2.

    ros2 launch avt_navigation navigate_route.launch.py
    ros2 launch avt_navigation navigate_route.launch.py map:=/path/to/campus_route.yaml
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    nav = get_package_share_directory('avt_navigation')
    gz = get_package_share_directory('avt_gazebo')
    mp = get_package_share_directory('avt_mapping')
    bringup = get_package_share_directory('nav2_bringup')
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(mp, 'maps', 'campus_route.yaml')),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('route_file', default_value=os.path.join(nav, 'config', 'route_waypoints.yaml')),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(gz, 'launch', 'sim.launch.py')),
                                 launch_arguments={'gui': LaunchConfiguration('gui')}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'bringup_launch.py')),
                                 launch_arguments={'map': LaunchConfiguration('map'), 'use_sim_time': 'true',
                                                   'params_file': os.path.join(nav, 'config', 'nav2_params.yaml'),
                                                   'autostart': 'true'}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'rviz_launch.py'))),
        TimerAction(period=10.0, actions=[
            Node(package='avt_navigation', executable='route_follower', output='screen',
                 parameters=[{'route_file': LaunchConfiguration('route_file'), 'use_sim_time': True}])]),
    ])
