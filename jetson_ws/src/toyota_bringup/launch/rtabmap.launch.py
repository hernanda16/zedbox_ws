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
    car_name = "her"
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    rtabmap =  Node(
        package="rtabmap_slam",
        executable="rtabmap",
        name="rtabmap",
        namespace="slam",
        parameters = [{
            # ============================================================
            # ROS / TF
            # ============================================================

            "use_sim_time": use_sim_time,

            "frame_id": "base_link",
            "map_frame_id": "real_map",

            # FAST-LIO local odometry frame
            "odom_frame_id": "",

            # RTAB-Map publishes map -> odom.
            "publish_tf": True,

            # Allow enough TF time, but don't stall excessively.
            "wait_for_transform": 0.5,


            # ============================================================
            # INPUTS
            # ============================================================

            "subscribe_scan": False,
            "subscribe_scan_cloud": True,

            # RGB + depth should both be enabled if you want visual loop
            # closures from your CARLA front camera.
            "subscribe_rgb": True,
            "subscribe_depth": True,

            "subscribe_rgbd": False,
            "subscribe_stereo": False,

            # Do not use RTAB-Map's own odometry nodes.
            "icp_odometry": False,
            "visual_odometry": False,

            # RTAB-Map itself doesn't need IMU here because FAST-LIO already
            # uses IMU for local odometry.
            "subscribe_imu": False,

            # Enable GNSS because you remap gps/fix.
            "subscribe_gps": True,

            # External odometry / FAST-LIO
            "subscribe_odom_info": False,

            # Synchronize sensors with odometry timestamp.
            "odom_sensor_sync": True,


            # ============================================================
            # SYNCHRONIZATION
            # ============================================================

            "approx_sync": True,

            # 30 is unnecessarily large for 20 Hz CARLA sensors.
            "sync_queue_size": 10,
            "topic_queue_size": 10,

            # CARLA sensor streams generally work well as best effort.
            #
            # 0 = system default
            # 1 = reliable
            # 2 = best effort
            "qos": 2,
            "qos_scan": 2,
            "qos_image": 2,
            "qos_camera_info": 2,
            "qos_gps": 2,
            "qos_odom": 2,


            # ============================================================
            # ODOMETRY UNCERTAINTY
            # ============================================================

            # DO NOT use 1e-10.
            #
            # That tells RTAB-Map FAST-LIO is essentially perfect, making
            # global graph corrections unnecessarily difficult.
            #
            # Start with small but realistic uncertainty.
            "odom_tf_linear_variance": 0.001,
            "odom_tf_angular_variance": 0.001,


            # ============================================================
            # RTAB-MAP GRAPH
            # ============================================================

            "Rtabmap/DetectionRate": "5.0",

            "Rtabmap/CreateIntermediateNodes": "False",

            # 0.11 is quite permissive.
            # Start a little more conservative.
            "Rtabmap/LoopThr": "0.15",

            # Enable GPS constraints.
            "Rtabmap/LoopGPS": "True",


            # ============================================================
            # MEMORY
            # ============================================================

            "Mem/STMSize": "30",

            # IMPORTANT:
            #
            # True  = mapping
            # False = localization using an existing map
            #
            # For building a new map:
            "Mem/IncrementalMemory": "True",

            # During mapping this should normally be false.
            "Mem/InitWMWithAllNodes": "False",

            "Mem/UseOdomFeatures": "False",
            "Mem/NotLinkedNodesKept": "False",

            # Correct spelling is Similarity, not Similaritys.
            "Mem/RehearsalSimilarity": "0.45",


            # ============================================================
            # VISUAL FEATURES
            # ============================================================

            # 2000 is excessive for 640x480 on Jetson.
            "Kp/MaxFeatures": "600",

            "Vis/MaxFeatures": "600",

            "Vis/MaxDepth": "20.0",

            # 7 is a bit permissive for a road environment.
            "Vis/MinInliers": "15",


            # ============================================================
            # RGB-D / GRAPH UPDATES
            # ============================================================

            "RGBD/Enabled": "True",

            # Correct the most recent trajectory after optimization.
            "RGBD/OptimizeFromGraphEnd": "True",

            # FAST-LIO already provides strong neighbor constraints.
            # Refining every neighbor with ICP costs CPU and can introduce
            # unnecessary corrections.
            "RGBD/NeighborLinkRefining": "False",

            # Ground vehicle: create nodes every ~25 cm or meaningful turn.
            "RGBD/LinearUpdate": "0.25",

            # ~5.7 degrees
            "RGBD/AngularUpdate": "0.10",

            # Reject very inconsistent optimization corrections.
            "RGBD/OptimizeMaxError": "3.0",

            "RGBD/InvertedReg": "False",

            # Local geometric loop-closure search.
            "RGBD/ProximityPathMaxNeighbors": "2",

            "RGBD/ProximityMaxGraphDepth": "50",

            "RGBD/ProximityByTime": "False",
            "RGBD/ProximityBySpace": "True",

            # Your previous 40 m is very large and increases matching work.
            "RGBD/LocalRadius": "15.0",


            # ============================================================
            # REGISTRATION
            # ============================================================

            # 2 = visual + ICP.
            #
            # This is what I recommend because you have:
            #   RGB-D for visual loop closures
            #   LiDAR for geometric validation
            "Reg/Strategy": "2",

            # Car operates on the ground.
            "Reg/Force3DoF": "True",


            # ============================================================
            # ICP
            # ============================================================

            "Icp/Strategy": "1",

            # 1.5 m was rather permissive.
            "Icp/MaxTranslation": "1.0",

            # 0.9 rad is ~52 degrees, too loose for neighboring road poses.
            # ~23 degrees is already generous.
            "Icp/MaxRotation": "0.4",

            # Ignore points very close to vehicle body.
            "Icp/RangeMin": "1.0",

            "Icp/RangeMax": "25.0",

            # 1 m correspondence is reasonable initially.
            "Icp/MaxCorrespondenceDistance": "1.0",

            # 15 iterations should be enough because FAST-LIO already
            # provides the initial guess.
            "Icp/Iterations": "15",

            "Icp/PointToPlane": "True",

            # 0.5 m throws away too much structure for a VLP16-like cloud.
            "Icp/VoxelSize": "0.20",

            # Add an explicit overlap requirement.
            "Icp/CorrespondenceRatio": "0.10",

            "Icp/PointToPlaneMinComplexity": "0.03",

            "Icp/PointToPlaneLowComplexityStrategy": "1",


            # ============================================================
            # OPTIMIZER
            # ============================================================

            # 2 = GTSAM if your RTAB-Map build has it.
            "Optimizer/Strategy": "2",

            "Optimizer/Iterations": "20",

            "Optimizer/Epsilon": "0.00001",

            # Start false. Enable robust optimization only if you actually
            # encounter false loop closures.
            "Optimizer/Robust": "False",

            # You're forcing 3DoF anyway.
            "Optimizer/GravitySigma": "0.3",

            "Optimizer/VarianceIgnored": "False",

            "Optimizer/LandmarksIgnored": "False",

            # IMPORTANT:
            # False allows GPS / prior constraints to influence the graph.
            "Optimizer/PriorsIgnored": "False",

            "GTSAM/Incremental": "False",


            # ============================================================
            # BAYES LOOP-CLOSURE DETECTION
            # ============================================================

            # I would leave RTAB-Map defaults unless you have a measured
            # reason to customize Bayes prediction.
            #
            # Remove your manually entered Bayes/PredictionLC initially.
            "Bayes/PredictionMargin": "0",
            "Bayes/FullPredictionUpdate": "False",


            # ============================================================
            # ODOM PARAMETERS
            # ============================================================
            #
            # These mainly apply to RTAB-Map's own odometry nodes.
            # Because FAST-LIO is your odometry, most Odom/* settings are
            # unnecessary on the rtabmap SLAM node.
            #
            # Therefore remove:
            #
            # Odom/Strategy
            # Odom/ResetCountdown
            # Odom/Holonomic
            # Odom/ScanKeyFrameThr
            # Odom/AlignWithGround
            # Odom/FilteringStrategy


            # ============================================================
            # OCCUPANCY GRID
            # ============================================================

            # 0 = LiDAR.
            "Grid/Sensor": "0",

            # Don't use near-body cloud.
            "Grid/RangeMin": "1.0",

            # Your LiDAR only has 25 m range.
            # 150 m does nothing useful.
            "Grid/RangeMax": "25.0",

            # 0.3 m was rather coarse.
            #
            # For a ~2 m wide vehicle/Nav2:
            # 0.10 m gives a much better costmap.
            "Grid/CellSize": "0.10",

            # Use LiDAR instead of depth for occupancy.
            "Grid/FromDepth": "False",

            "Grid/IncrementalMapping": "True",

            "Grid/Scan2dUnknownSpaceFilled": "False",

            # Enable free-space ray tracing.
            "Grid/RayTracing": "True",

            # Your LiDAR is mounted at 1.8 m.
            #
            # Be careful with 0.7 m here. Depending on the sensor transform,
            # this can discard a lot of useful obstacle geometry.
            "Grid/MaxObstacleHeight": "2.0",

            # Ground extraction:
            #
            # For CARLA's clean LiDAR, normals segmentation is useful.
            "Grid/NormalsSegmentation": "True",

            # Map publishing can remain low-rate.
            "Grid/UpdateRate": "1.0",

            "GridGlobal/UpdateError": "0.04",
        }],
        remappings=[
            ("odom", "/fast_lio/odometry"),
            ("gps/fix", "/carla/her/gnss"),
            ("scan_cloud", "/carla/her/lidar"),
            ("rgb/image", "/carla/her/rgb_front/image"),
            ("rgb/camera_info", "/carla/her/rgb_front/camera_info"),
            ("depth/image", "/carla/her/depth_front/image"),
        ],
        output="screen",
        respawn=True,
    )

    rtabmap_slam = Node(
        package="rtabmap_slam",
        executable="rtabmap",
        name="rtabmap",
        namespace="slam",
        parameters=[{
            "use_sim_time": use_sim_time,
            "frame_id": "base_link",
            "map_frame_id": "real_map",
            "odom_frame_id": "odom",

            "subscribe_cloud": False,
            "subscribe_scan_cloud": True,
            "subscribe_scan": False,
            "subscribe_imu": False,
            "subscribe_stereo": False,
            "subscribe_rgb": True,
            "subscribe_rgbd": False,
            "subscribe_depth": True,
            "subscribe_gps": False,
            "qos_scan": 1,
            "wait_for_transform": 2.0,
            "Threads": 10,  # Added by Azzam

            "publish_tf": True,
            "approx_sync": True,
            # CARLA camera and LiDAR sensors run at 20 Hz. Reject older data
            # instead of pairing one sensor frame with the next one.
            "approx_sync_max_interval": 0.05,
            "sync_queue_size": 30,
            "topic_queue_size": 30,
            'qos': 1,
            "wait_for_transform": 2.0,
            "icp_odometry": False,
            "visual_odometry": False,
            "odom_tf_linear_variance": 0.001,
            "odom_tf_angular_variance": 0.001,

            "Rtabmap/DetectionRate": "5.0",  # Added by Azzam
            "Rtabmap/CreateIntermediateNodes": "False",
            "Rtabmap/LoopThr": "0.11",  # Routine period untuk cek loop closure
            "Rtabmap/LoopGPS": "True",  # Routine period untuk cek loop closure

            "Mem/STMSize": "10",  # Let the start of a short loop enter working memory sooner.
            "Mem/IncrementalMemory": "False",  # Start in localization mode; switched manually with service.
            "Mem/InitWMWithAllNodes": "True",  # Load the existing rtabmap.db for initial localization.
            "Mem/RehearsalSimilarity": "0.45",
            "Mem/UseOdomFeatures": "False",  #
            "Mem/NotLinkedNodesKept": "False",  # Keep unlinked nodes
            "Mem/BinDataKept": "True",
            "Mem/RawDescriptorsKept": "True",
            # CARLA publishes depth as 32FC1, for which PNG is the compatible
            # RTAB-Map database compression format.
            "Mem/DepthCompressionFormat": ".png",

            "Kp/MaxFeatures": "600",
            # "Kp/DetectorStrategy": "2", # Full ORB saja

            "RGBD/Enabled": "True", #
            "RGBD/OptimizeFromGraphEnd": "False",  # True agar robot tidak lompat
            # Keep consecutive graph links equal to DLIO odometry. ICP remains
            # enabled below to validate proximity/loop-closure constraints.
            "RGBD/NeighborLinkRefining": "False",
            "RGBD/AngularUpdate": "0.4",  # Added from documentation
            "RGBD/LinearUpdate": "0.4",  # Added from documentation
            "RGBD/OptimizeMaxError": "3.0",
            "RGBD/InvertedReg": "False",  # Added from documentation
            "RGBD/ProximityPathMaxNeighbors": "5",
            # Search the whole graph for a proximity closure. A depth of 20
            # can exclude the beginning of even a small loop at 5 Hz.
            "RGBD/ProximityMaxGraphDepth": "0",
            "RGBD/ProximityByTime": "False",
            "RGBD/ProximityBySpace": "True",
            "RGBD/LocalRadius": "40.0",

            "Optimizer/Strategy": "2",  # Added by Azzam
            "Optimizer/Iterations": "10",  # Added by Azzam
            "Optimizer/Epsilon": "0.00001",  # Added by Azzam
            "Optimizer/Robust": "False",  # Added by Azzam
            "Optimizer/GravitySigma": "0.3",
            "Optimizer/VarianceIgnored": "False",
            "Optimizer/LandmarksIgnored": "False",  # Added by Azzam
            "Optimizer/PriorsIgnored": "True",  # Added by Azzam
            "GTSAM/Incremental": "False",  # Added by Azzam
            "Bayes/PredictionMargin": "0",  # Added by Azzam
            "Bayes/FullPredictionUpdate": "False",  # Added by Azzam
            "Bayes/PredictionLC": "0.1 0.36 0.30 0.16 0.062 0.0151 0.00255 0.000324 2.5e-05 1.3e-06 4.8e-08 1.2e-09 1.9e-11 2.2e-13 1.7e-15 8.5e-18 2.9e-20 6.9e-23",  # Added by Azzam
            "Odom/Strategy": "0",  # Added by Azzam
            "Odom/ResetCountdown": "0",  # Added by Azzam
            "Odom/Holonomic": "False",  # Added by Azzam
            "Odom/ScanKeyFrameThr": "0.9",  # Added by Azzam, semakin kecil semakin sering lidar update
            "Odom/AlignWithGround": "True",  # Added by Azzam
            "Odom/FilteringStrategy": "1",

            # Visual place recognition proposes global loop closures, then
            # LiDAR ICP validates their geometry.
            "Reg/Strategy": "2",
            "Reg/Force3DoF": "True",  # Added by Azzam
            "Icp/Strategy": "1",  # Added by Azzam
            "Icp/MaxTranslation": "1.0",
            "Icp/MaxRotation": "0.4",
            "Icp/RangeMin": "0.0",  # Added by Azzam
            "Icp/RangeMax": "25.0",  # Added by Azzam
            "Icp/MaxCorrespondenceDistance": "0.5",
            "Icp/Iterations": "30",  # Added by Azzam
            "Icp/PointToPlane": "True",  # Added by Azzam
            "Icp/VoxelSize": "0.20",
            "Icp/CorrespondenceRatio": "0.10",
            "Icp/PointToPlaneMinComplexity": "0.03",  # to be more robust to long corridors with low geometry
            "Icp/PointToPlaneLowComplexityStrategy": "1",  # to be more robust to long corridors with low geometry

            "Vis/MaxDepth": "20.0",
            "Vis/MaxFeatures": "600",
            "Vis/MinInliers": "15",
            # "Vis/FeatureType": "2",
            # "Vis/EpipolarGeometryVar": "0.2",

            "Grid/Sensor": "0",  # Added to suppress warning
            "Grid/RangeMin": "0.0",  # Added by Azzam
            "Grid/RangeMax": "150.0",  # Added by Azzam
            "Grid/NormalsSegmentation": 'false', # Use passthrough filter to detect obstacles
            "Grid/MaxGroundHeight": "0.3",
            "Grid/UpdateRate": "1.0",  # Update map every 1 second (default is often higher)
            "Grid/CellSize": "0.3",  # Increase cell size to reduce map density
            "Grid/FromDepth": "False",  # Added from documentation
            "Grid/IncrementalMapping": "True",  # Added from documentation
            "Grid/Scan2dUnknownSpaceFilled": "False",  # Added by Azzam
            "GridGlobal/UpdateError": "0.04",  # Added by Azzam
            "Grid/RayTracing": "False",  # Added by Azzam
            'Grid/MaxObstacleHeight':'0.7',  # All points over 1 meter are ignored

            # Depth dari lidar 
            # "gen_depth": True,
            # "gen_depth_decimation": 4,
            # "gen_depth_fill_holes_size": 2,
            # "gen_depth_fill_iterations": 1,
            # "gen_depth_fill_holes_error": 0.3,

        }],
        remappings=[
            # odom_frame_id="odom" makes RTAB-Map use TF odom->base_link.
            # Keep the topic remap correct if topic odometry is enabled later.
            # ("odom", "/dlio/odom_node/odom"), # DLIO
            ("odom", "/Odometry"), # FAST_LIO
            ("gps/fix", "/carla/her/gnss"),
            ("scan_cloud", "/carla/her/lidar"),
            ("rgb/image", "/carla/her/rgb_front/image"),
            ("rgb/camera_info", "/carla/her/rgb_front/camera_info"),
            ("depth/image", "/carla/her/depth_front/image"),
            ("initialpose", "/initialpose")
        ],
        arguments=["--ros-args", "--log-level", "info"],
        respawn=True,
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use the CARLA simulation clock',
        ),
        # rtabmap,
        rtabmap_slam,
    ])
