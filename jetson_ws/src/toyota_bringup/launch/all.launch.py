import os
from launch_ros.actions import Node
from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    Command,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_xml.launch_description_sources import XMLLaunchDescriptionSource

from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    TimerAction,
)

def generate_launch_description():
    car_name = LaunchConfiguration('car_name')
    use_sim_time = LaunchConfiguration('use_sim_time')
    objects_definition_file = LaunchConfiguration('objects_definition_file')

    carla_ros_bridge_launch_file = os.path.join(
        get_package_share_directory('carla_ros_bridge'), 
        'carla_ros_bridge.launch.py'
    )

    carla_spawn_launch_file = os.path.join(
        get_package_share_directory('carla_spawn_objects'), 
        'carla_spawn_objects.launch.py'
    )

    steer_mirror_node = Node(
        package='g923_ros_control',
        executable='steer_mirror_node',
        name='steer_mirror_node',
        arguments=[
            '--role', car_name,
            '--config', '/home/pcsistem/ros2_ws/src/g923_ros_control/g923_ros_control/wheel_config.ini',
        ],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    bringup_launch_file = os.path.join(
        get_package_share_directory('toyota_bringup'), 
        'launch', 'bringup.launch.py'
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'car_name',
            default_value='her',
            description='CARLA role name used for sensor topics and control',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use CARLA simulation time',
        ),
        DeclareLaunchArgument(
            'objects_definition_file',
            default_value=os.path.join(
                get_package_share_directory('carla_spawn_objects'),
                'config',
                'object_her.json',
            ),
            description='CARLA actors and sensor configuration JSON',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(carla_ros_bridge_launch_file),
            launch_arguments={
                'ego_vehicle_role_name': PythonExpression(["['", car_name, "']"]),
                'use_sim_time': use_sim_time,
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(carla_spawn_launch_file),
            launch_arguments={
                'objects_definition_file': objects_definition_file,
            }.items(),
        ),
        steer_mirror_node,

        TimerAction(
            period=10.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(bringup_launch_file),
                    launch_arguments={
                        'car_name': car_name,
                        'use_sim_time': use_sim_time,
                    }.items(),
                ),
            ],
        ),
    ])
