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

    zed_camera_launch_file = os.path.join(
        get_package_share_directory('zed_wrapper'),
        'launch',
        'zed_camera.launch.py',
    )

    # Kamera dipilih berdasarkan serial agar identitasnya tetap.
    # camera_id = '-1' menonaktifkan pemilihan berdasarkan indeks perangkat.
    action_camera_1 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(zed_camera_launch_file),
        launch_arguments={
            'camera_model': 'zedx',
            'camera_name': 'zed_01',
            'camera_id': '-1',
            'serial_number': '46835502',
            'publish_urdf': 'true',
            'publish_tf': 'false',
            'publish_map_tf': 'false',
            'publish_imu_tf': 'true',
            'enable_ipc': 'false',
            'use_sim_time': 'false',
            'ros_params_override_path': LaunchConfiguration('zed_config'),
        }.items(),
    )

    action_camera_2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(zed_camera_launch_file),
        launch_arguments={
            'camera_model': 'zedx',
            'camera_name': 'zed_02',
            'camera_id': '-1',
            'serial_number': '42283959',
            'publish_urdf': 'true',
            'publish_tf': 'false',
            'publish_map_tf': 'false',
            'publish_imu_tf': 'true',
            'enable_ipc': 'false',
            'use_sim_time': 'false',
            'ros_params_override_path': LaunchConfiguration('zed_config'),
        }.items(),
    )

    # Profil streaming dan filter D455 berada di YAML, termasuk nama filter NEON
    # yang sudah digunakan pada perangkat ARM64 ini.
    action_realsense = Node(
        package='realsense2_camera',
        executable='realsense2_camera_node',
        name='realsense',
        namespace='',
        output='screen',
        parameters=[LaunchConfiguration('realsense_config'), {
            'camera_name': 'realsense',
            'serial_no': '_252222300203',
            'publish_tf': True,
        }],
    )

    # Base_link di tengah kedua ZED; offset pemasangan diatur di bawah.
    # x maju, y kiri, z atas (meter); sudut dalam radian.
    # Kamera 1 mengarah 16 derajat ke kiri, kamera 2 ke kanan.
    # Child frame harus sesuai camera_name + '_camera_link'.
    tf_camera_1_to_base_link = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_zed_01_tf',
        arguments=[
            '--x', '-0.067236',
            '--y', '0.090864', 
            '--z', '0.0',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.637045',  #0.279253
            '--frame-id', 'base_link',
            '--child-frame-id', 'zed_01_camera_link',
        ],
    )

    tf_fovl_camera_1 = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='fovl_to_zed_01_tf',
        arguments=[
            '--x', '0.0',
            '--y', '0.0', 
            '--z', '0.0',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.64577',
            '--frame-id', 'zed_01_camera_link',
            '--child-frame-id', 'fovl_01_camera_link',
        ],
    )

    tf_fovr_camera_1 = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='fovr_to_zed_01_tf',
        arguments=[
            '--x', '0.0',
            '--y', '0.0',
            '--z', '0.0',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '-0.64577',
            '--frame-id', 'zed_01_camera_link',
            '--child-frame-id', 'fovr_01_camera_link',
        ],
    )

    tf_camera_2_to_base_link = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_zed_02_tf',
        arguments=[
            '--x', '-0.067236',
            '--y', '-0.090864',
            '--z', '0.0',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '-0.637045',  #-0.279253
            '--frame-id', 'base_link',
            '--child-frame-id', 'zed_02_camera_link',
        ],
    )

    tf_fovl_camera_2 = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='fovl_to_zed_02_tf',
        arguments=[
            '--x', '0.0',
            '--y', '0.0', 
            '--z', '0.0',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '0.64577',
            '--frame-id', 'zed_02_camera_link',
            '--child-frame-id', 'fovl_02_camera_link',
        ],
    )

    tf_fovr_camera_2 = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='fovr_to_zed_02_tf',
        arguments=[
            '--x', '0.0',
            '--y', '0.0',
            '--z', '0.0',
            '--roll', '0.0',
            '--pitch', '0.0',
            '--yaw', '-0.64577',
            '--frame-id', 'zed_02_camera_link',
            '--child-frame-id', 'fovr_02_camera_link',
        ],
    )

    # RealSense terpasang terbalik: roll 180 derajat (pi radian).
    # X/Y/Z masih nol; ubah sesuai posisi pemasangan terhadap base_link.
    tf_realsense_to_base_link = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_realsense_tf',
        arguments=[
            '--x', '0.0',
            '--y', '0.0',
            '--z', '0.0',
            '--roll', '3.141592653589793',
            '--pitch', '0.0',
            '--yaw', '0.0',
            '--frame-id', 'base_link',
            '--child-frame-id', 'realsense_link',
        ],
    )

    action_imu_ekf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'dual_imu_ekf.launch.py')
        ),
        condition=IfCondition(LaunchConfiguration('use_imu_ekf')),
        launch_arguments={
            'config_file': LaunchConfiguration('imu_ekf_config'),
            'use_sim_time': 'false',
        }.items(),
    )

    action_pcl_merger = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'pcl_merger.launch.py')
        ),
        condition=IfCondition(LaunchConfiguration('use_pcl_merger')),
        launch_arguments={
            'config_file': LaunchConfiguration('pcl_merger_config'),
            'use_sim_time': 'false',
        }.items(),
    )

    action_dlio = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'dlio_multicam.launch.py')
        ),
        condition=IfCondition(LaunchConfiguration('use_dlio')),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'zenoh_config',
            default_value=os.path.join(bringup_share, 'config', 'zenoh_zedbox.json5'),
            description='Zenoh configuration for the ZED Box publisher bridge',
        ),
        DeclareLaunchArgument(
            'zed_config',
            default_value=os.path.join(bringup_share, 'config', 'zed_streaming.yaml'),
            description='ROS parameter overrides shared by both ZED X cameras',
        ),
        DeclareLaunchArgument(
            'realsense_config',
            default_value=os.path.join(bringup_share, 'config', 'realsense_streaming.yaml'),
            description='D455 stream profiles and point cloud filter parameters',
        ),
        DeclareLaunchArgument(
            'use_imu_ekf',
            default_value='true',
            choices=['true', 'false'],
            description='Launch dual_imu_ekf to fuse zed_01 and zed_02 IMUs into /zed_rig/imu/fused',
        ),
        DeclareLaunchArgument(
            'imu_ekf_config',
            default_value=os.path.join(bringup_share, 'config', 'dual_imu_ekf.yaml'),
            description='YAML config for dual_imu_ekf',
        ),
        DeclareLaunchArgument(
            'use_pcl_merger',
            default_value='false',
            choices=['true', 'false'],
            description='Optionally launch local ZED pointcloud_merger -> /zedbox/lidar_cloud',
        ),
        DeclareLaunchArgument(
            'pcl_merger_config',
            default_value=os.path.join(bringup_share, 'config', 'zedbox_pcl_merger.yaml'),
            description='YAML config for optional ZED Box pointcloud_merger',
        ),
        DeclareLaunchArgument(
            'use_dlio',
            default_value='false',
            choices=['true', 'false'],
            description='Optionally launch multi-camera DLIO alongside ZED Box bringup',
        ),

        # action_zenoh,

        tf_camera_1_to_base_link,
        tf_camera_2_to_base_link,
        tf_realsense_to_base_link,
        # tf_fovl_camera_1,
        # tf_fovr_camera_1,
        # tf_fovl_camera_2,
        # tf_fovr_camera_2,

        GroupAction(actions=[action_camera_1], scoped=True),
        GroupAction(actions=[action_camera_2], scoped=True),
        # GroupAction(actions=[action_realsense], scoped=True),

        action_imu_ekf,
        action_pcl_merger,
        action_dlio,
    ])
