"""Bring up the A* navigator (optionally with Gazebo).

Simulation, all-in-one::

    ros2 launch tb3_astar_nav astar_nav.launch.py sim:=true

Simulation with the Gazebo GUI::

    ros2 launch tb3_astar_nav astar_nav.launch.py sim:=true gui:=true

Real robot / already-running simulation::

    ros2 launch tb3_astar_nav astar_nav.launch.py \
        map:=$HOME/map.yaml publish_static_tf:=false use_sim_time:=false \
        stamped_cmd_vel:=false
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

sys.path.insert(0, os.path.dirname(__file__))
from sim_bringup import simulation_actions  # noqa: E402


def generate_launch_description() -> LaunchDescription:
    share = get_package_share_directory('tb3_astar_nav')

    map_file = LaunchConfiguration('map')
    waypoints_file = LaunchConfiguration('waypoints_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    initial_x = LaunchConfiguration('initial_x')
    initial_y = LaunchConfiguration('initial_y')
    initial_yaw = LaunchConfiguration('initial_yaw')
    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')
    autostart = LaunchConfiguration('autostart')
    loop = LaunchConfiguration('loop')
    max_speed = LaunchConfiguration('max_speed')
    publish_static_tf = LaunchConfiguration('publish_static_tf')
    model = LaunchConfiguration('model')
    sim = LaunchConfiguration('sim')
    gui = LaunchConfiguration('gui')

    arguments = [
        DeclareLaunchArgument(
            'map',
            default_value=os.path.join(share, 'maps', 'turtlebot3_world.yaml'),
            description='Map YAML used by the A* planner'),
        DeclareLaunchArgument(
            'waypoints_file',
            default_value=str(Path.home() / 'multi_goal_02' / 'waypoints.csv'),
            description='CSV mission file (empty disables autostart)'),
        DeclareLaunchArgument(
            'autostart', default_value='false',
            description='Start the CSV mission immediately'),
        DeclareLaunchArgument(
            'loop', default_value='false',
            description='Repeat the CSV mission after success'),
        DeclareLaunchArgument(
            'accept_goals', default_value='true',
            description='Handle /goal_pose (disable while recording)'),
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
            'initial_x', default_value='-2.0',
            description='Robot pose in the map frame at start (x)'),
        DeclareLaunchArgument(
            'initial_y', default_value='-0.5',
            description='Robot pose in the map frame at start (y)'),
        DeclareLaunchArgument(
            'initial_yaw', default_value='0.0',
            description='Robot pose in the map frame at start (yaw)'),
        DeclareLaunchArgument(
            'spawn_x', default_value='-2.0',
            description='Robot spawn x in the Gazebo world'),
        DeclareLaunchArgument(
            'spawn_y', default_value='-0.5',
            description='Robot spawn y in the Gazebo world'),
        DeclareLaunchArgument(
            'publish_static_tf', default_value='true',
            description='Publish map->odom from the initial pose '
                        '(disable when AMCL/Nav2/SLAM provides it)'),
        DeclareLaunchArgument(
            'max_speed', default_value='0.15',
            description='Maximum linear speed [m/s]'),
        DeclareLaunchArgument(
            'stamped_cmd_vel', default_value='true',
            description='Publish geometry_msgs/TwistStamped (TurtleBot3 '
                        'Jazzy simulation); false for plain Twist'),
        DeclareLaunchArgument(
            'log_dir', default_value='',
            description='Mission log directory (default: next to the CSV)'),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='Open RViz2 with the A* layout'),
    ]

    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_odom',
        arguments=[
            '--x', initial_x, '--y', initial_y, '--z', '0',
            '--yaw', initial_yaw,
            '--frame-id', 'map', '--child-frame-id', 'odom',
        ],
        condition=IfCondition(publish_static_tf),
    )

    navigator = Node(
        package='tb3_astar_nav',
        executable='astar_navigator',
        name='astar_navigator',
        output='screen',
        parameters=[{
            'map_yaml': map_file,
            'waypoints_file': waypoints_file,
            'autostart': ParameterValue(autostart, value_type=bool),
            'accept_goals': ParameterValue(
                LaunchConfiguration('accept_goals'), value_type=bool),
            'loop': ParameterValue(loop, value_type=bool),
            'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
            'max_linear_speed': ParameterValue(max_speed, value_type=float),
            'publish_cmd_vel_stamped': ParameterValue(
                LaunchConfiguration('stamped_cmd_vel'), value_type=bool),
            'log_dir': LaunchConfiguration('log_dir'),
            'publish_debug_grid': True,
        }],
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
        + simulation_actions(sim, gui, model, spawn_x, spawn_y, use_sim_time)
        + [static_tf, navigator, rviz])
