import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory('toyota_bringup')
    default_config = os.path.join(
        bringup_share, 'config', 'zedbox_pcl_merger.yaml'
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file',
            default_value=default_config,
            description='YAML parameter file for pointcloud_merger node',
        ),
        DeclareLaunchArgument(
            'node_name',
            default_value='pointcloud_merger',
            description='ROS node name for the point cloud merger',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation clock',
        ),
        Node(
            package='toyota_bringup',
            executable='pointcloud_merger',
            name=LaunchConfiguration('node_name'),
            output='screen',
            parameters=[
                LaunchConfiguration('config_file'),
                {'use_sim_time': LaunchConfiguration('use_sim_time')},
            ],
        ),
    ])
