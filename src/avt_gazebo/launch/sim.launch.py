"""Start Gazebo with the campus world, spawn the vehicle at the route start,
and bridge its sensors to ROS 2.  Subteam 2 (World) + Subteam 1 (Vehicle).

    ros2 launch avt_gazebo sim.launch.py            # with Gazebo window
    ros2 launch avt_gazebo sim.launch.py gui:=false # headless (faster, CI)
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def spawn(context):
    with open(LaunchConfiguration('route_file').perform(context)) as f:
        p = yaml.safe_load(f)['spawn']
    return [Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-name', 'avt_car', '-topic', 'robot_description',
                            '-x', str(p['x']), '-y', str(p['y']), '-z', str(p['z']), '-Y', str(p['yaw'])])]


def gz(context):
    args = '-r -v 2 ' + LaunchConfiguration('world').perform(context)
    if LaunchConfiguration('gui').perform(context) != 'true':
        args = '-s --headless-rendering ' + args
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': args, 'on_exit_shutdown': 'true'}.items())]


def generate_launch_description():
    gz_pkg = get_package_share_directory('avt_gazebo')
    nav_pkg = get_package_share_directory('avt_navigation')
    desc_pkg = get_package_share_directory('avt_description')
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=os.path.join(gz_pkg, 'worlds', 'campus_route.sdf')),
        DeclareLaunchArgument('route_file', default_value=os.path.join(nav_pkg, 'config', 'route_waypoints.yaml')),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        # Lets Gazebo find package://avt_description/meshes/... in the car model
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                               os.pathsep.join([os.path.join(gz_pkg, 'worlds'), os.path.dirname(desc_pkg)])),
        OpaqueFunction(function=gz),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(desc_pkg, 'launch', 'rsp.launch.py'))),
        OpaqueFunction(function=spawn),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': os.path.join(gz_pkg, 'config', 'gz_bridge.yaml'), 'use_sim_time': True}]),
        Node(package='rviz2', executable='rviz2', arguments=['-d', os.path.join(desc_pkg, 'rviz', 'avt.rviz')],
             parameters=[{'use_sim_time': True}], condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
