"""Start the ROS 2 DDS bridge with a config file and optional endpoints."""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration


def _launch_bridge(context):
    config_path = LaunchConfiguration('zenoh_config').perform(context)
    if not os.path.isfile(config_path):
        raise RuntimeError(f'Zenoh configuration file not found: {config_path}')

    cmd = ['zenoh-bridge-ros2dds', '-c', config_path]
    # Empty overrides preserve the endpoints defined in the config file.
    for argument, option in (
        ('zenoh_connect', '--connect'),
        ('zenoh_listen', '--listen'),
    ):
        endpoint = LaunchConfiguration(argument).perform(context).strip()
        if endpoint:
            cmd.extend([option, endpoint])

    return [ExecuteProcess(
        cmd=cmd,
        name='zenoh_bridge_ros2dds',
        output='screen',
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_zenoh',
            default_value='true',
            choices=['true', 'false'],
            description='Start zenoh-bridge-ros2dds alongside the ROS nodes',
        ),
        DeclareLaunchArgument(
            'zenoh_config',
            description='Path to the Zenoh JSON5 configuration file',
        ),
        DeclareLaunchArgument(
            'zenoh_connect',
            default_value='',
            description='Override the connect endpoint, e.g. tcp/192.168.100.102:7447; '
                        'empty uses the config file',
        ),
        DeclareLaunchArgument(
            'zenoh_listen',
            default_value='',
            description='Override the listen endpoint, e.g. tcp/0.0.0.0:7447; '
                        'empty uses the config file',
        ),
        OpaqueFunction(
            function=_launch_bridge,
            condition=IfCondition(LaunchConfiguration('use_zenoh')),
        ),
    ])
