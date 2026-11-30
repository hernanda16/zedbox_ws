# Workspace Overview (`zedbox_ws`)

This is a single merged Windows editing workspace that syncs via SFTP (`.vscode/sftp.json`) to **two ROS 2 ARM64 Linux devices**. Treat this file as lightweight factual background only; always prioritize the active user prompt.

## Devices & Roles

- **ZED Box (`zedbox` profile — Main Processing Hub)**
  - Hosts **2× ZED X** stereo cameras (`zed_01`, `zed_02`) and optionally **RealSense D455**.
  - Runs all primary sensor fusion, localization, and mapping (**Dual-IMU EKF**, **Multi-Source DLIO**, obstacle detection, etc.).
- **Jetson Orin (`orin` profile — Edge Camera Host)**
  - Hosts **2× Orbbec Astra Pro Plus** cameras (`astra_01`, `astra_02`).
  - Pre-processes/merges Orbbec point clouds locally and streams compact data over **Zenoh** (`zenoh-bridge-ros2dds`) to the ZED Box.

## Folder Mapping (See `.vscode/sftp.json` for Exact Sync Rules)

| Local Path | Synced To | Contents |
| :--- | :--- | :--- |
| `jetson_ws/src/toyota_bringup/` | **ZED Box + Jetson Orin** | Launch files, Zenoh configs, sensor configs, `dual_imu_ekf`, `pointcloud_merger`, `obstacle_detection` |
| `jetson_ws/src/direct_lidar_inertial_odometry/` | **ZED Box only** | Multi-source depth-camera DLIO (`dlio_odom_node`, `dlio_map_node`) |
| `jetson_ws/src/web_ui/` | **ZED Box only** | Web UI package |
| `ros2_ws/src/zed-*` | **ZED Box only** | Stereolabs ZED ROS 2 wrapper & examples |
| `ros2_ws/src/OrbbecSDK_ROS2/` | **Jetson Orin only** | Orbbec Astra ROS 2 driver |
| `jetson_ws/src/github/`, root files, `.agent/` | **Local only (not synced)** | Reference repos & local agent docs |

## Coordinate Frames & Hardware Notes

- Root body frame is `base_link` (centered between `zed_01` and `zed_02`).
- **ZED Box static TFs** in `toyota_bringup/launch/zedbox.launch.py` match the validated 3D CAD bracket — do not alter them unless asked.
- **Orbbec Astra static TFs** in `toyota_bringup/launch/jetson.launch.py` are placeholders until the physical Astra bracket is finalized.
- Builds (`colcon build`) and runtime verification happen on the Linux target hosts, not on Windows.

For optional deeper reference (topic names, launch files, Zenoh rules, and build commands), see `.agent/workspace_context.md`.
