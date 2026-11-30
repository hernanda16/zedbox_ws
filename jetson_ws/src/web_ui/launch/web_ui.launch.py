from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("http_host", default_value="0.0.0.0"),
        DeclareLaunchArgument("http_port", default_value="8000"),
        DeclareLaunchArgument("ui_root_path", default_value=""),
        Node(
            package="web_ui",
            executable="ui_server.py",
            name="http_server_node",
            output="screen",
            parameters=[{
                "http_host": LaunchConfiguration("http_host"),
                "http_port": LaunchConfiguration("http_port"),
                "ui_root_path": LaunchConfiguration("ui_root_path"),
            }],
        ),
    ])
