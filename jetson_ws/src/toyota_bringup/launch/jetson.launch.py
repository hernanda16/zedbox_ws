import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory('toyota_bringup')
    action_zenoh = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_share, 'launch', 'zenoh.launch.py')),
        launch_arguments={'zenoh_config': LaunchConfiguration('zenoh_config')}.items(),
    )

    astra_camera_launch_file = os.path.join(
        get_package_share_directory('orbbec_camera'),
        'launch',
        'astra_pro_plus.launch.py',
    )

    action_camera_1 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(astra_camera_launch_file),
        launch_arguments={
            'camera_name': 'astra_01',
            'serial_number': 'ACRL653005A',
            'device_num': '2',
            'publish_tf': 'true',

            'enable_color': 'true',
            'color_width': '640',
            'color_height': '480',
            'color_fps': '30',

            'enable_depth': 'true',
            'depth_width': '640',
            'depth_height': '480',
            'depth_fps': '30',

            'enable_ir': 'false',
            'enable_point_cloud': 'false',
            'enable_colored_point_cloud': 'true',
            'depth_registration': 'false',
        }.items(),
    )

    action_camera_2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(astra_camera_launch_file),
        launch_arguments={
            'camera_name': 'astra_02',
            'serial_number': 'ACRLC23002S',
            'device_num': '2',
            'publish_tf': 'true',

            'enable_color': 'true',
            'color_width': '640',
            'color_height': '480',
            'color_fps': '30',

            'enable_depth': 'true',
            'depth_width': '640',
            'depth_height': '480',
            'depth_fps': '30',

            'enable_ir': 'false',
            'enable_point_cloud': 'false',
            'enable_colored_point_cloud': 'true',
            'depth_registration': 'false',
        }.items(),
    )

    tf_camera_1_to_base_link = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_astra_01_tf',
        arguments=[
            '--x', '0.0',
            '--y', '0.20',
            '--z', '0.0',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'astra_01_link',
        ],
    )

    tf_camera_2_to_base_link = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_astra_02_tf',
        arguments=[
            '--x', '0.0',
            '--y', '-0.20',
            '--z', '0.0',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'astra_02_link',
        ],
    )

    action_pcl_merger = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'pcl_merger.launch.py')
        ),
        condition=IfCondition(LaunchConfiguration('use_pcl_merger')),
        launch_arguments={
            'config_file': LaunchConfiguration('pcl_merger_config'),
            'node_name': 'jetson_pcl_merger',
            'use_sim_time': 'false',
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'zenoh_config',
            default_value=os.path.join(bringup_share, 'config', 'zenoh_jetson.json5'),
            description='Zenoh configuration for the Jetson subscriber bridge',
        ),
        DeclareLaunchArgument(
            'use_pcl_merger',
            default_value='true',
            choices=['true', 'false'],
            description='Merge and voxelize astra_01 + astra_02 into /jetson/lidar_cloud at 30 Hz',
        ),
        DeclareLaunchArgument(
            'pcl_merger_config',
            default_value=os.path.join(bringup_share, 'config', 'jetson_pcl_merger.yaml'),
            description='YAML config for Jetson Orin Orbbec pointcloud_merger',
        ),
        action_zenoh,
        tf_camera_1_to_base_link,
        tf_camera_2_to_base_link,
        GroupAction(actions=[action_camera_1], scoped=True),
        GroupAction(actions=[action_camera_2], scoped=True),
        action_pcl_merger,
    ])
