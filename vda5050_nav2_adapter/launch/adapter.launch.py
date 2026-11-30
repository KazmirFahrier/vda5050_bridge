# Copyright 2026 vda5050_bridge contributors
# SPDX-License-Identifier: Apache-2.0
"""Launch the VDA 5050 adapter with a parameter file."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start_adapter(context):
    overrides = {
        'use_sim_time': LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'}
    serial_number = LaunchConfiguration('serial_number').perform(context)
    if serial_number:
        overrides['serial_number'] = serial_number
    return [Node(
        package='vda5050_nav2_adapter',
        executable='vda5050_adapter',
        name='vda5050_adapter',
        namespace=LaunchConfiguration('namespace'),
        output='screen',
        parameters=[LaunchConfiguration('params_file'), overrides],
        # A namespaced Nav2 publishes its transforms on <namespace>/tf.
        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
    )]


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('vda5050_nav2_adapter'), 'config', 'adapter.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='YAML file with the adapter parameters'),
        DeclareLaunchArgument(
            'namespace', default_value='',
            description='Namespace of the robot (for multi-robot setups)'),
        DeclareLaunchArgument(
            'serial_number', default_value='',
            description='Overrides serial_number of the parameter file when not empty'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use the simulation clock'),
        OpaqueFunction(function=start_adapter),
    ])
