from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    dlio_pkg = FindPackageShare('direct_lidar_inertial_odometry')

    default_dlio_yaml = PathJoinSubstitution(
        [dlio_pkg, 'cfg', 'dlio_multicam.yaml']
    )
    default_params_yaml = PathJoinSubstitution(
        [dlio_pkg, 'cfg', 'params_multicam.yaml']
    )
    rviz_config_path = PathJoinSubstitution([dlio_pkg, 'launch', 'zed_dlio.rviz'])

    return LaunchDescription([
        DeclareLaunchArgument(
            'rviz',
            default_value='true',
            choices=['true', 'false'],
            description='Launch RViz visualization (default false for headless ZED Box)',
        ),
        DeclareLaunchArgument(
            'imu_topic',
            default_value='/zed_rig/imu/fused',
            description='Fused IMU topic in base_link from dual_imu_ekf',
        ),
        DeclareLaunchArgument(
            'dlio_yaml',
            default_value=default_dlio_yaml,
            description='Path to multi-camera DLIO configuration YAML',
        ),
        DeclareLaunchArgument(
            'params_yaml',
            default_value=default_params_yaml,
            description='Path to multi-camera DLIO tuning parameters YAML',
        ),
        DeclareLaunchArgument(
            'use_map_node',
            default_value='true',
            choices=['true', 'false'],
            description='Launch dlio_map_node alongside dlio_odom_node',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            choices=['true', 'false'],
            description='Use simulation clock',
        ),
        Node(
            package='direct_lidar_inertial_odometry',
            executable='dlio_odom_node',
            name='dlio_odom_node',
            output='screen',
            emulate_tty=True,
            parameters=[
                LaunchConfiguration('dlio_yaml'),
                LaunchConfiguration('params_yaml'),
                {'use_sim_time': LaunchConfiguration('use_sim_time')},
            ],
            remappings=[
                ('imu', LaunchConfiguration('imu_topic')),
                ('odom', 'dlio/odom_node/odom'),
                ('pose', 'dlio/odom_node/pose'),
                ('path', 'dlio/odom_node/path'),
                ('kf_pose', 'dlio/odom_node/keyframes'),
                ('kf_cloud', 'dlio/odom_node/pointcloud/keyframe'),
                ('deskewed', 'dlio/odom_node/pointcloud/deskewed'),
            ],
        ),
        Node(
            package='direct_lidar_inertial_odometry',
            executable='dlio_map_node',
            name='dlio_map_node',
            output='screen',
            condition=IfCondition(LaunchConfiguration('use_map_node')),
            parameters=[
                LaunchConfiguration('dlio_yaml'),
                LaunchConfiguration('params_yaml'),
                {'use_sim_time': LaunchConfiguration('use_sim_time')},
            ],
            remappings=[
                ('keyframes', 'dlio/odom_node/pointcloud/keyframe'),
                ('map', 'dlio/map_node/map'),
            ],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='dlio_rviz',
            arguments=['-d', rviz_config_path],
            output='screen',
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
