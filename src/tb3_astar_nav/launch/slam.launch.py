"""SLAM mapping for TurtleBot3 (slam_toolbox) + optional Gazebo.

Typical use::

    # 1) start Gazebo + SLAM + RViz
    ros2 launch tb3_astar_nav slam.launch.py sim:=true

    # 2) drive with the keyboard (another terminal)
    ros2 run turtlebot3_teleop turtlebot3_teleop_key

    # 3) save the map (another terminal)
    ./tools/save_map.sh ~/map

    # 4) navigate with A* using the new map (see README)
    ros2 launch tb3_astar_nav astar_nav.launch.py sim:=true \\
        map:=$HOME/map.yaml initial_x:=0 initial_y:=0 initial_yaw:=0
"""

from __future__ import annotations

import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

sys.path.insert(0, os.path.dirname(__file__))
from sim_bringup import simulation_actions  # noqa: E402


def generate_launch_description() -> LaunchDescription:
    share = get_package_share_directory('tb3_astar_nav')
    slam_share = get_package_share_directory('slam_toolbox')

    use_sim_time = LaunchConfiguration('use_sim_time')
    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')

    arguments = [
        DeclareLaunchArgument(
            'sim', default_value='false',
            description='Start Gazebo (headless server) and spawn TurtleBot3'),
        DeclareLaunchArgument(
            'gui', default_value='false',
            description='Start the Gazebo GUI (needs a display)'),
        DeclareLaunchArgument(
            'model', default_value=os.environ.get('TURTLEBOT3_MODEL', 'burger'),
            description='TurtleBot3 model (burger, waffle, waffle_pi)'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='true',
            description='Use the Gazebo clock'),
        DeclareLaunchArgument(
            'spawn_x', default_value='-2.0',
            description='Robot spawn x in the Gazebo world'),
        DeclareLaunchArgument(
            'spawn_y', default_value='-0.5',
            description='Robot spawn y in the Gazebo world'),
        DeclareLaunchArgument(
            'params_file',
            default_value=os.path.join(
                slam_share, 'config', 'mapper_params_online_async.yaml'),
            description='slam_toolbox parameter file'),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='Open RViz2'),
    ]

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_share, 'launch', 'online_async_launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'slam_params_file': LaunchConfiguration('params_file'),
            'autostart': 'true',
        }.items(),
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='log',
        parameters=[{
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
        }],
        arguments=['-d', os.path.join(share, 'rviz', 'astar_nav.rviz')],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return LaunchDescription(
        arguments
        + simulation_actions(
            LaunchConfiguration('sim'), LaunchConfiguration('gui'),
            LaunchConfiguration('model'), spawn_x, spawn_y, use_sim_time)
        + [slam, rviz])
