# Detailed Workspace Reference (Optional)

Quick lookup for packages, launch files, topics, and build commands across **ZED Box** and **Jetson Orin**.

## Key Launch Files (`jetson_ws/src/toyota_bringup/launch/`)

| Launch File | Target Host | Purpose |
| :--- | :--- | :--- |
| `zedbox.launch.py` | ZED Box | Brings up Zenoh, validated static TFs, `zed_01` + `zed_02` (with `publish_imu_tf:=true`), `dual_imu_ekf` (`use_imu_ekf:=true`), optional `pointcloud_merger` (`use_pcl_merger:=false`), and optional DLIO (`use_dlio:=false`). |
| `jetson.launch.py` | Jetson Orin | Brings up Zenoh, Astra static TFs, `astra_01` + `astra_02`, and 30 Hz edge `pointcloud_merger` (`use_pcl_merger:=true` → `/jetson/lidar_cloud`). |
| `dual_imu_ekf.launch.py` | ZED Box | Standalone launcher for `dual_imu_ekf` (config: `config/dual_imu_ekf.yaml`). |
| `pcl_merger.launch.py` | Either | Standalone launcher for `pointcloud_merger` (configs: `config/zedbox_pcl_merger.yaml`, `config/jetson_pcl_merger.yaml`). |
| `dlio_multicam.launch.py` | ZED Box | Launches multi-source `dlio_odom_node` + `dlio_map_node` using `direct_lidar_inertial_odometry/cfg/{dlio_multicam.yaml,params_multicam.yaml}`. |
| `zenoh.launch.py` | Either | Starts `zenoh-bridge-ros2dds` with JSON5 config and optional `--connect` / `--listen` overrides. |
| `obstacle_detection.launch.py` | ZED Box | Crop-box obstacle segmentation node. |

## Core Topics & Frames

- **ZED Box Local Sensors**
  - `/zed_01/zed_node/point_cloud/cloud_registered` (`zed_01_left_camera_frame`, 15 Hz `REDUCED` 224×128)
  - `/zed_02/zed_node/point_cloud/cloud_registered` (`zed_02_left_camera_frame`, 15 Hz `REDUCED` 224×128)
  - `/zed_01/zed_node/imu/data` (`zed_01_imu_link`, 200 Hz)
  - `/zed_02/zed_node/imu/data` (`zed_02_imu_link`, 200 Hz)
- **ZED Box Fused Outputs**
  - `/zed_rig/imu/fused` (`base_link`, fixed 150.0 Hz `sensor_msgs/msg/Imu`, gravity preserved, lever-arm compensated)
  - `/zedbox/lidar_cloud` (`base_link`, optional 15 Hz merged & voxelized ZED cloud)
  - `/dlio/odom_node/odom`, `/dlio/odom_node/pose`, `/dlio/odom_node/path`, `/dlio/map_node/map`, TF `odom -> base_link`
- **Jetson Orin → ZED Box (via Zenoh)**
  - `/jetson/lidar_cloud` (`base_link`, 15 Hz XYZ-only voxelized cloud merged from `astra_01` + `astra_02`)
  - `/tf_static`

## Zenoh Configuration Files

- `jetson_ws/src/toyota_bringup/config/zenoh_zedbox.json5` — ZED Box bridge (`connect` endpoint + `allow.publishers` / `allow.subscribers`)
- `jetson_ws/src/toyota_bringup/config/zenoh_jetson.json5` — Jetson Orin bridge (`listen` endpoint + `allow.publishers` / `allow.subscribers`)

## Target Build Commands

### On ZED Box
```bash
cd ~/jetson_ws
colcon build --packages-select toyota_bringup direct_lidar_inertial_odometry --symlink-install
source install/setup.bash
```

### On Jetson Orin
```bash
cd ~/jetson_ws
colcon build --packages-select toyota_bringup --symlink-install
source install/setup.bash
```
