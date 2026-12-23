# Copyright 2026 vda5050_bridge contributors
# SPDX-License-Identifier: Apache-2.0
"""
Several TurtleBot3s in one Gazebo world, each with its own Nav2 stack.

Used by fleet_nav2_test.py. It starts the same things as Nav2's own
cloned_multi_tb3_simulation_launch.py, without two problems of that file:

- It lets Gazebo start while the world file is still being written. When
  Gazebo is quicker, it finds no file and ends, and everything else waits
  for ever. Here the file is complete before anything is started.
- It bridges the simulation clock once per robot. The two streams arrive out
  of order, time seems to jump back, and every node on simulation time empties
  its transform buffer. Here there is one bridge for the clock.
"""

import json
import os
import subprocess
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable, DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
    OpaqueFunction, RegisterEventHandler, Shutdown)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def xacro(*arguments):
    return subprocess.run(
        ['xacro', *arguments], check=True, stdout=subprocess.PIPE, text=True).stdout


def write(directory, name, text):
    path = os.path.join(directory, name)
    with open(path, 'w') as file:
        file.write(text)
    return path


def robot(name, x, y, yaw, nav2, sim, directory):
    """Return what belongs to one robot: model, topics, transforms, Nav2."""
    model = xacro(f'namespace:={name}', os.path.join(sim, 'urdf', 'gz_waffle.sdf.xacro'))
    with open(os.path.join(sim, 'configs', 'turtlebot3_waffle_bridge.yaml')) as file:
        topics = [entry for entry in yaml.safe_load(file) if entry['topic_name'] != '/clock']
    with open(os.path.join(sim, 'urdf', 'turtlebot3_waffle.urdf')) as file:
        description = file.read()
    return [
        Node(
            package='ros_gz_sim', executable='create', namespace=name, output='screen',
            arguments=['-name', name, '-file', write(directory, name + '.sdf', model),
                       '-x', str(x), '-y', str(y), '-z', '0.01', '-Y', str(yaw)]),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', namespace=name,
            output='screen',
            parameters=[{
                'config_file': write(directory, name + '_bridge.yaml', yaml.safe_dump(topics)),
                'expand_gz_topic_names': True, 'use_sim_time': True}]),
        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            name='robot_state_publisher', namespace=name, output='screen',
            parameters=[{'use_sim_time': True, 'robot_description': description}],
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'bringup_launch.py')),
            launch_arguments={
                'namespace': name, 'use_namespace': 'True', 'slam': 'False',
                'map': os.path.join(nav2, 'maps', 'tb3_sandbox.yaml'),
                'use_sim_time': 'True', 'autostart': 'True',
                'params_file': os.path.join(nav2, 'params', 'nav2_multirobot_params_all.yaml'),
            }.items()),
    ]


def start(context):
    nav2 = get_package_share_directory('nav2_bringup')
    sim = get_package_share_directory('nav2_minimal_tb3_sim')
    directory = tempfile.TemporaryDirectory(prefix='two_robots_')
    world = write(
        directory.name, 'world.sdf',
        xacro('headless:=True', os.path.join(sim, 'worlds', 'tb3_sandbox.sdf.xacro')))
    actions = [
        RegisterEventHandler(OnShutdown(on_shutdown=lambda *_: directory.cleanup())),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(sim, 'models')),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(sim)),
        # Without Gazebo there is nothing to wait for.
        ExecuteProcess(cmd=['gz', 'sim', '-r', '-s', world], output='screen', on_exit=Shutdown()),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge', name='clock_bridge',
            output='screen', arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),
    ]
    for name, (x, y, yaw) in json.loads(LaunchConfiguration('robots').perform(context)).items():
        actions += robot(name, x, y, yaw, nav2, sim, directory.name)
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'robots', description='Where each robot starts: {"name": [x, y, yaw], ...}'),
        OpaqueFunction(function=start),
    ])
