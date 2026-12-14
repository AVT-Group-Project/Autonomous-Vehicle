"""One command to map a route:
   Gazebo + vehicle + slam_toolbox + the route driver (drives the route by itself).

    ros2 launch avt_mapping map_route.launch.py                   # campus route
    ros2 launch avt_mapping map_route.launch.py track:=test_track  # test track
    # when the driver logs "Route finished", save the map:
    ros2 run nav2_map_server map_saver_cli -f ~/avt_ws/src/avt_mapping/maps/campus_route --ros-args -p use_sim_time:=true
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    gz = get_package_share_directory('avt_gazebo')
    mp = get_package_share_directory('avt_mapping')
    nav = get_package_share_directory('avt_navigation')
    def opaque(context):
        track = LaunchConfiguration('track').perform(context)
        if track == 'campus':
            world, route = 'campus_route.sdf', 'route_waypoints.yaml'
        else:
            world, route = f'{track}.sdf', f'{track}_route.yaml'
        world = os.path.join(gz, 'worlds', world)
        route = os.path.join(nav, 'config', route)
        return [
            IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(gz, 'launch', 'sim.launch.py')),
                                     launch_arguments={'gui': LaunchConfiguration('gui'), 'rviz': LaunchConfiguration('rviz'),
                                                       'world': world, 'route_file': route}.items()),
            # Give Gazebo and SLAM a few seconds to start before driving.
            TimerAction(period=8.0, actions=[
                Node(package='avt_navigation', executable='route_driver', output='screen',
                     parameters=[{'route_file': route, 'speed': LaunchConfiguration('speed'), 'use_sim_time': True}])]),
        ]

    return LaunchDescription([
        DeclareLaunchArgument('track', default_value='campus', description='campus or test_track'),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('speed', default_value='1.5'),
        OpaqueFunction(function=opaque),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(mp, 'launch', 'slam.launch.py'))),
    ])
