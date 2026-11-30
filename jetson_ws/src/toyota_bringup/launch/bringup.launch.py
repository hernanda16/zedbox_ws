import os
from launch_ros.actions import Node
from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource

from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    TimerAction,
)

def generate_launch_description():
    car_name = LaunchConfiguration('car_name', default='her')
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    tf_map_empty = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="tf_map_empty",
        arguments=["0.00","0.00","0.00","0.00","0.00","0.00","map","odom",
            "--ros-args","--log-level","error",],
        respawn=True,
        parameters=[{
            "use_sim_time": use_sim_time,
        }],
    )

    tf_body_to_base_link = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="tf_body_to_base_link",
        arguments=["0.00","0.00","0.00","0.00","0.00","0.00","base_link",car_name,
            "--ros-args","--log-level","error",],
        respawn=True,
        parameters=[{
            "use_sim_time": use_sim_time,
        }],
    )

    tf_lidar_to_sensor = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="tf_lidar_to_sensor",
        arguments=["0.00","0.00","0.00","0.00","0.00","0.00","sensor","base_link",
            "--ros-args","--log-level","error",],
        respawn=True,
        parameters=[{
            "use_sim_time": use_sim_time,
        }],
    )

    # ================ her/lidar ================
    # - Translation: [0.000, 0.000, 1.800]
    # - Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.000, 1.000]
    # - Rotation: in RPY (radian) [0.000, -0.000, 0.000]
    # - Rotation: in RPY (degree) [0.000, -0.000, 0.000]
    # - Matrix:

    # ================ her/imu ================
    # - Translation: [0.000, 0.000, 0.800]
    # - Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.000, 1.000]
    # - Rotation: in RPY (radian) [0.000, -0.000, 0.000]
    # - Rotation: in RPY (degree) [0.000, -0.000, 0.000]
    # - Matrix:

    # ================ her/gnss ================
    # - Translation: [0.000, 0.000, 1.700]
    # - Rotation: in Quaternion (xyzw) [0.000, 0.000, 0.000, 1.000]
    # - Rotation: in RPY (radian) [0.000, -0.000, 0.000]
    # - Rotation: in RPY (degree) [0.000, -0.000, 0.000]
    # - Matrix:

    # ================ her/rgb_front ================
    # - Translation: [1.500, 0.000, 1.500]
    # - Rotation: in Quaternion (xyzw) [-0.500, 0.500, -0.500, 0.500]
    # - Rotation: in RPY (radian) [-1.571, 0.000, -1.571]
    # - Rotation: in RPY (degree) [-90.000, 0.000, -90.000]
    # - Matrix:

    # ================ her/depth_front ================
    # - Translation: [1.500, 0.000, 1.500]
    # - Rotation: in Quaternion (xyzw) [-0.500, 0.500, -0.500, 0.500]
    # - Rotation: in RPY (radian) [-1.571, 0.000, -1.571]
    # - Rotation: in RPY (degree) [-90.000, 0.000, -90.000]
    # - Matrix:

    lidar_static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_to_lidar_tf",
        arguments=[
            "--x", "0.0",
            "--y", "0.0",
            "--z", "1.8",
            "--qx", "0.0",
            "--qy", "0.0",
            "--qz", "0.0",
            "--qw", "1.0",
            "--frame-id", "body",
            "--child-frame-id", "lidar_link",
        ],
        parameters=[{
            "use_sim_time": use_sim_time,
        }],
    )

    imu_static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_to_imu_tf",
        arguments=[
            "--x", "0.0",
            "--y", "0.0",
            "--z", "0.8",
            "--qx", "0.0",
            "--qy", "0.0",
            "--qz", "0.0",
            "--qw", "1.0",
            "--frame-id", "body",
            "--child-frame-id", "imu_link",
        ],
        parameters=[{
            "use_sim_time": True,
        }],
    )

    gnss_static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_to_gnss_tf",
        arguments=[
            "--x", "0.0",
            "--y", "0.0",
            "--z", "1.7",
            "--qx", "0.0",
            "--qy", "0.0",
            "--qz", "0.0",
            "--qw", "1.0",
            "--frame-id", "body",
            "--child-frame-id", "gps_link",
        ],
        parameters=[{
            "use_sim_time": use_sim_time,
        }],
    )

    rgb_static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_to_rgb_tf",
        arguments=[
            "--x", "1.5",
            "--y", "0.0",
            "--z", "1.5",
            "--qx", "-0.5",
            "--qy", "0.5",
            "--qz", "-0.5",
            "--qw", "0.5",
            "--frame-id", "body",
            "--child-frame-id", "rgb_front_link",
        ],
        parameters=[{
            "use_sim_time": use_sim_time,
        }],
    )

    depth_static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_to_depth_tf",
        arguments=[
            "--x", "1.5",
            "--y", "0.0",
            "--z", "1.5",
            "--qx", "-0.5",
            "--qy", "0.5",
            "--qz", "-0.5",
            "--qw", "0.5",
            "--frame-id", "body",
            "--child-frame-id", "depth_front_link",
        ],
        parameters=[{
            "use_sim_time": use_sim_time,
        }],
    )

   
    fastlio_launch_file = os.path.join(
        get_package_share_directory('fast_lio'), 
        'launch', 'mapping.launch.py'
    )

    carla_localization_relay = Node(
        package="carla_localization_relay",
        executable="sensor_relay.py",
        name="sensor_relay",
        output="screen",
        parameters=[{
            "lidar_topic": f"/carla/{car_name}/lidar",
            "imu_topic": f"/carla/{car_name}/imu",
        }],
    )

    depth_camera_to_pointcloud = Node(
        package="carla_localization_relay",
        executable="depth_camera_to_pointcloud.py",
        name="depth_camera_to_pointcloud",
        output="screen",
        parameters=[{
            "car_name": car_name,
            "use_sim_time": use_sim_time,
            "depth_pixel_stride": 2,
            "depth_min_range": 0.5,
            "depth_max_range": 80.0,
        }],
    )

    rviz2 = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d",os.path.join(
            get_package_share_directory('toyota_bringup'),
            'rviz', 'carla.rviz'),
            "--ros-args","--log-level","error",]
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'car_name',
            default_value='her',
            description='CARLA role name used to build sensor topic names',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use CARLA simulation time',
        ),
        # tf_map_empty,
        tf_body_to_base_link,
        tf_lidar_to_sensor,
        # depth_camera_to_pointcloud,

        # lidar_static_tf,
        # imu_static_tf,
        # gnss_static_tf,
        # rgb_static_tf,
        # depth_static_tf,

        # carla_localization_relay,

        # IncludeLaunchDescription(
        #    PythonLaunchDescriptionSource(fastlio_launch_file),
        #    launch_arguments={
        #        'use_sim_time': use_sim_time,
        #        'config_file': 'carla.yaml',
        #        'rviz': 'true',
        #    }.items(),
        # ),

        #rviz2,
    ])
