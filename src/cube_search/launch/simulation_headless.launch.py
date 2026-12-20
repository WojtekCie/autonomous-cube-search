"""Symulacja bez okna Gazebo: serwer renderuje kamere i lidar przez EGL, bez serwera X.

Ten sam swiat, robot, Nav2 + AMCL i losowanie kostek co w `arm05_sim world.launch.py`.
Symulacja arm05_sim: Kamil Młodzikowski, https://github.com/kamilmlodzikowski/arm05_sim
Przydatne na komputerze bez karty NVIDIA, przez ssh i do nagrywania przebiegow:
    ros2 launch cube_search simulation_headless.launch.py aruco_seed:=7
"""
import os
import random

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            SetEnvironmentVariable, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def include(package, launch_file, **arguments):
    path = os.path.join(get_package_share_directory(package), 'launch', launch_file)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(path),
                                    launch_arguments=arguments.items())


def generate_launch_description():
    sim = get_package_share_directory('arm05_sim')
    models = [os.path.join(sim, 'models'),
              os.path.join(get_package_share_directory('turtlebot3_gazebo'), 'models'),
              os.environ.get('GZ_SIM_RESOURCE_PATH', '')]
    world = os.path.join(sim, 'worlds', 'arm_house.world')

    return LaunchDescription([
        DeclareLaunchArgument('aruco_seed', default_value=str(random.randint(0, 9999999)),
                              description='ziarno losowania pozycji kostek'),
        SetEnvironmentVariable('TURTLEBOT3_MODEL', 'waffle'),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.pathsep.join(filter(None, models))),
        include('ros_gz_sim', 'gz_sim.launch.py', on_exit_shutdown='true',
                gz_args=f'-r -s --headless-rendering -v2 {world}'),
        include('turtlebot3_gazebo', 'robot_state_publisher.launch.py', use_sim_time='true'),
        include('turtlebot3_gazebo', 'spawn_turtlebot3.launch.py', x_pose='0.0', y_pose='0.0'),
        include('nav2_bringup', 'bringup_launch.py', use_sim_time='true', autostart='true',
                map=os.path.join(sim, 'map', 'map.yaml'),
                params_file=os.path.join(sim, 'param', 'waffle.yaml')),
        TimerAction(period=5.0, actions=[
            Node(package='arm05_sim', executable='spawn_aruco.py', namespace='spawn_cubes',
                 output='screen', arguments=['--seed', LaunchConfiguration('aruco_seed')])]),
    ])
