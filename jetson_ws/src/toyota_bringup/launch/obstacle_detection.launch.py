from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "input_topic",
            default_value="/zed/zed_node/point_cloud/cloud_registered",
        ),
        DeclareLaunchArgument(
            "crop_frame",
            default_value="zed_left_camera_frame",
        ),
        DeclareLaunchArgument("min_x", default_value="0.0"),
        DeclareLaunchArgument("max_x", default_value="5.0"),
        DeclareLaunchArgument("min_y", default_value="-5.0"),
        DeclareLaunchArgument("max_y", default_value="5.0"),
        DeclareLaunchArgument("min_z", default_value="-1.5"),
        DeclareLaunchArgument("max_z", default_value="1.5"),
        DeclareLaunchArgument("display_voxel_size", default_value="0.20"),
        DeclareLaunchArgument("max_display_points", default_value="20000"),
        DeclareLaunchArgument("processing_rate", default_value="10.0"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        Node(
            package="toyota_bringup",
            executable="obstacle_detection",
            name="obstacle_detection",
            output="screen",
            parameters=[{
                "input_topic": LaunchConfiguration("input_topic"),
                "crop_frame": LaunchConfiguration("crop_frame"),
                "min_x": LaunchConfiguration("min_x"),
                "max_x": LaunchConfiguration("max_x"),
                "min_y": LaunchConfiguration("min_y"),
                "max_y": LaunchConfiguration("max_y"),
                "min_z": LaunchConfiguration("min_z"),
                "max_z": LaunchConfiguration("max_z"),
                "display_voxel_size": LaunchConfiguration("display_voxel_size"),
                "max_display_points": LaunchConfiguration("max_display_points"),
                "processing_rate": LaunchConfiguration("processing_rate"),
                "use_sim_time": LaunchConfiguration("use_sim_time"),
            }],
        ),
    ])
