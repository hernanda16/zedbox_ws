/***********************************************************
 *                                                         *
 * Copyright (c)                                           *
 *                                                         *
 * The Verifiable & Control-Theoretic Robotics (VECTR) Lab *
 * University of California, Los Angeles                   *
 *                                                         *
 * Authors: Kenny J. Chen, Ryan Nemiroff, Brett T. Lopez   *
 * Contact: {kennyjchen, ryguyn, btlopez}@ucla.edu         *
 *                                                         *
 ***********************************************************/

#include "dlio/odom.h"
#include "dlio/utils.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <queue>

#include "rclcpp/qos.hpp"

dlio::OdomNode::OdomNode()
    : Node("dlio_odom_node"), tf_buffer_(this->get_clock()) {

  this->getParams();

  this->num_threads_ =
      std::max(1, std::min(this->num_threads_, omp_get_max_threads()));

  this->dlio_initialized = false;
  this->first_valid_scan = false;
  this->first_imu_received = false;
  if (this->imu_calibrate_) {
    this->imu_calibrated = false;
  } else {
    this->imu_calibrated = true;
  }
  this->deskew_status = false;
  this->deskew_size = 0;
  this->main_loop_running = false;
  this->new_submap_is_ready = false;
  this->length_traversed = 0.;
  this->distance_prev_position = Eigen::Vector3f::Zero();
  this->distance_prev_position_initialized = false;
  this->last_debug_print_time_ = -std::numeric_limits<double>::infinity();
  this->last_path_publish_time_ = -std::numeric_limits<double>::infinity();

  this->tf_listener_ =
      std::make_shared<tf2_ros::TransformListener>(this->tf_buffer_);

  this->lidar_cb_group =
      this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  if (this->pointcloud_topics_.empty()) {
    auto lidar_sub_opt = rclcpp::SubscriptionOptions();
    lidar_sub_opt.callback_group = this->lidar_cb_group;
    this->lidar_sub = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "pointcloud", 1,
        std::bind(&dlio::OdomNode::callbackPointCloud, this,
                  std::placeholders::_1),
        lidar_sub_opt);
  } else {
    // Keep camera ingestion on a single MutuallyExclusive group so at most one
    // executor thread preprocesses clouds and IMU/GICP threads are never starved.
    this->multi_lidar_cb_group =
        this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    this->source_clouds_.resize(this->pointcloud_topics_.size());
    this->last_fused_seqs_.assign(this->pointcloud_topics_.size(), 0);
    this->last_ingest_times_.assign(this->pointcloud_topics_.size(),
                                    rclcpp::Time(0, 0, RCL_ROS_TIME));

    auto multi_sub_opt = rclcpp::SubscriptionOptions();
    multi_sub_opt.callback_group = this->multi_lidar_cb_group;
    for (std::size_t idx = 0; idx < this->pointcloud_topics_.size(); ++idx) {
      auto sub = this->create_subscription<sensor_msgs::msg::PointCloud2>(
          this->pointcloud_topics_[idx], 1,
          [this, idx](const sensor_msgs::msg::PointCloud2::SharedPtr pc) {
            this->callbackMultiPointCloud(idx, pc);
          },
          multi_sub_opt);
      this->multi_lidar_subs.push_back(sub);
    }

    const double rate = std::max(1.0, this->fusion_rate_);
    this->fusion_timer = this->create_wall_timer(
        std::chrono::duration<double>(1.0 / rate),
        std::bind(&dlio::OdomNode::callbackMultiSourceFusion, this),
        this->lidar_cb_group);

    RCLCPP_INFO(
        this->get_logger(),
        "DLIO multi-source mode active: %zu topics @ %.1f Hz (tf_extrinsics=%s, "
        "range=[%.2f, %.2f]m, per_src_voxel=%.2fm)",
        this->pointcloud_topics_.size(), rate,
        this->use_tf_extrinsics_ ? "true" : "false", this->min_range_,
        this->max_range_, this->per_source_voxel_res_);
  }

  this->imu_cb_group =
      this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  auto imu_sub_opt = rclcpp::SubscriptionOptions();
  imu_sub_opt.callback_group = this->imu_cb_group;
  const auto imu_sub_qos =
      rclcpp::QoS(rclcpp::KeepLast(50)).best_effort().durability_volatile();
  this->imu_sub = this->create_subscription<sensor_msgs::msg::Imu>(
      "imu", imu_sub_qos,
      std::bind(&dlio::OdomNode::callbackImu, this, std::placeholders::_1),
      imu_sub_opt);

  this->odom_pub = this->create_publisher<nav_msgs::msg::Odometry>("odom", 1);
  this->pose_pub =
      this->create_publisher<geometry_msgs::msg::PoseStamped>("pose", 1);
  this->path_pub = this->create_publisher<nav_msgs::msg::Path>("path", 1);
  this->kf_pose_pub =
      this->create_publisher<geometry_msgs::msg::PoseArray>("kf_pose", 1);
  this->kf_cloud_pub =
      this->create_publisher<sensor_msgs::msg::PointCloud2>("kf_cloud", 1);
  this->deskewed_pub =
      this->create_publisher<sensor_msgs::msg::PointCloud2>("deskewed", 1);

  this->br = std::make_shared<tf2_ros::TransformBroadcaster>(*this);

  this->publish_timer =
      this->create_wall_timer(std::chrono::duration<double>(0.01),
                              std::bind(&dlio::OdomNode::publishPose, this));

  this->T = Eigen::Matrix4f::Identity();
  this->T_prior = Eigen::Matrix4f::Identity();
  this->T_corr = Eigen::Matrix4f::Identity();

  this->origin = Eigen::Vector3f(0., 0., 0.);
  this->state.p = Eigen::Vector3f(0., 0., 0.);
  this->state.q = Eigen::Quaternionf(1., 0., 0., 0.);
  this->state.v.lin.b = Eigen::Vector3f(0., 0., 0.);
  this->state.v.lin.w = Eigen::Vector3f(0., 0., 0.);
  this->state.v.ang.b = Eigen::Vector3f(0., 0., 0.);
  this->state.v.ang.w = Eigen::Vector3f(0., 0., 0.);

  this->lidarPose.p = Eigen::Vector3f(0., 0., 0.);
  this->lidarPose.q = Eigen::Quaternionf(1., 0., 0., 0.);

  this->imu_meas.stamp = 0.;
  this->imu_meas.ang_vel[0] = 0.;
  this->imu_meas.ang_vel[1] = 0.;
  this->imu_meas.ang_vel[2] = 0.;
  this->imu_meas.lin_accel[0] = 0.;
  this->imu_meas.lin_accel[1] = 0.;
  this->imu_meas.lin_accel[2] = 0.;

  this->imu_buffer.set_capacity(this->imu_buffer_size_);
  this->first_imu_stamp = 0.;
  this->prev_imu_stamp = 0.;

  this->original_scan = std::make_shared<const pcl::PointCloud<PointType>>();
  this->deskewed_scan = std::make_shared<const pcl::PointCloud<PointType>>();
  this->current_scan = std::make_shared<const pcl::PointCloud<PointType>>();
  this->submap_cloud = std::make_shared<const pcl::PointCloud<PointType>>();

  this->num_processed_keyframes = 0;

  this->submap_hasChanged = true;
  this->submap_kf_idx_prev.clear();

  this->first_scan_stamp = 0.;
  this->elapsed_time = 0.;

  this->convex_hull.setDimension(3);
  this->concave_hull.setDimension(3);
  this->concave_hull.setAlpha(this->keyframe_thresh_dist_);
  this->concave_hull.setKeepInformation(true);

  this->gicp.setCorrespondenceRandomness(this->gicp_k_correspondences_);
  this->gicp.setNumThreads(this->num_threads_);
  this->gicp.setMaxCorrespondenceDistance(this->gicp_max_corr_dist_);
  this->gicp.setMaximumIterations(this->gicp_max_iter_);
  this->gicp.setTransformationEpsilon(this->gicp_transformation_ep_);
  this->gicp.setRotationEpsilon(this->gicp_rotation_ep_);
  this->gicp.setInitialLambdaFactor(this->gicp_init_lambda_factor_);

  this->gicp_temp.setCorrespondenceRandomness(this->gicp_k_correspondences_);
  this->gicp_temp.setNumThreads(this->num_threads_);
  this->gicp_temp.setMaxCorrespondenceDistance(this->gicp_max_corr_dist_);
  this->gicp_temp.setMaximumIterations(this->gicp_max_iter_);
  this->gicp_temp.setTransformationEpsilon(this->gicp_transformation_ep_);
  this->gicp_temp.setRotationEpsilon(this->gicp_rotation_ep_);
  this->gicp_temp.setInitialLambdaFactor(this->gicp_init_lambda_factor_);

  pcl::Registration<PointType, PointType>::KdTreeReciprocalPtr temp;
  this->gicp.setSearchMethodSource(temp, true);
  this->gicp.setSearchMethodTarget(temp, true);
  this->gicp_temp.setSearchMethodSource(temp, true);
  this->gicp_temp.setSearchMethodTarget(temp, true);

  this->geo.first_opt_done = false;
  this->geo.prev_vel = Eigen::Vector3f(0., 0., 0.);

  pcl::console::setVerbosityLevel(pcl::console::L_ERROR);

  this->crop.setNegative(true);
  this->crop.setMin(Eigen::Vector4f(-this->crop_size_, -this->crop_size_,
                                    -this->crop_size_, 1.0));
  this->crop.setMax(Eigen::Vector4f(this->crop_size_, this->crop_size_,
                                    this->crop_size_, 1.0));

  this->voxel.setLeafSize(this->vf_res_, this->vf_res_, this->vf_res_);

  this->metrics.spaciousness.push_back(0.);
  this->metrics.density.push_back(this->gicp_max_corr_dist_);

  // CPU Specs
  char CPUBrandString[0x40];
  memset(CPUBrandString, 0, sizeof(CPUBrandString));

  this->cpu_type = "";

#ifdef HAS_CPUID
  unsigned int CPUInfo[4] = {0, 0, 0, 0};
  __cpuid(0x80000000, CPUInfo[0], CPUInfo[1], CPUInfo[2], CPUInfo[3]);
  unsigned int nExIds = CPUInfo[0];
  for (unsigned int i = 0x80000000; i <= nExIds; ++i) {
    __cpuid(i, CPUInfo[0], CPUInfo[1], CPUInfo[2], CPUInfo[3]);
    if (i == 0x80000002)
      memcpy(CPUBrandString, CPUInfo, sizeof(CPUInfo));
    else if (i == 0x80000003)
      memcpy(CPUBrandString + 16, CPUInfo, sizeof(CPUInfo));
    else if (i == 0x80000004)
      memcpy(CPUBrandString + 32, CPUInfo, sizeof(CPUInfo));
  }
  this->cpu_type = CPUBrandString;
  boost::trim(this->cpu_type);
#endif

  FILE *file;
  struct tms timeSample;
  char line[128];

  this->lastCPU = times(&timeSample);
  this->lastSysCPU = timeSample.tms_stime;
  this->lastUserCPU = timeSample.tms_utime;

  file = fopen("/proc/cpuinfo", "r");
  this->numProcessors = 0;
  while (fgets(line, 128, file) != nullptr) {
    if (strncmp(line, "processor", 9) == 0)
      this->numProcessors++;
  }
  fclose(file);
}

dlio::OdomNode::~OdomNode() {
  this->finishMainLoop();
  if (this->submap_future.valid()) {
    this->submap_future.wait();
  }
}

void dlio::OdomNode::getParams() {

  // Version
  dlio::declare_param(this, "version", this->version_, "0.0.0");

  // Frames
  dlio::declare_param(this, "frames/odom", this->odom_frame, "odom");
  dlio::declare_param(this, "frames/baselink", this->baselink_frame,
                      "base_link");
  dlio::declare_param(this, "frames/lidar", this->lidar_frame, "lidar");
  dlio::declare_param(this, "frames/imu", this->imu_frame, "imu");
  dlio::declare_param(this, "frames/publishExtrinsicTf",
                      this->publish_extrinsic_tf_, true);

  // Multi-source & TF2 point cloud ingestion
  dlio::declare_param(this, "pointcloud/topics", this->pointcloud_topics_,
                      std::vector<std::string>{});
  dlio::declare_param(this, "pointcloud/useTfExtrinsics",
                      this->use_tf_extrinsics_, false);
  dlio::declare_param(this, "pointcloud/fusion/rate", this->fusion_rate_, 10.0);
  dlio::declare_param(this, "pointcloud/fusion/maxAge", this->fusion_max_age_,
                      0.25);
  dlio::declare_param(this, "pointcloud/fusion/minSources",
                      this->fusion_min_sources_, 1);
  dlio::declare_param(this, "pointcloud/fusion/motionCompensate",
                      this->fusion_motion_compensate_, true);
  dlio::declare_param(this, "pointcloud/fusion/maxClockSkew",
                      this->fusion_max_clock_skew_, 0.5);

  // Deskew Flag
  dlio::declare_param(this, "pointcloud/deskew", this->deskew_, true);

  // Gravity
  dlio::declare_param(this, "odom/gravity", this->gravity_, 9.80665);

  // Compute time offset between lidar and imu
  dlio::declare_param(this, "odom/computeTimeOffset", this->time_offset_,
                      false);

  // Keyframe Threshold
  dlio::declare_param(this, "odom/keyframe/threshD",
                      this->keyframe_thresh_dist_, 0.1);
  dlio::declare_param(this, "odom/keyframe/threshR", this->keyframe_thresh_rot_,
                      1.0);

  // Submap
  dlio::declare_param(this, "odom/submap/keyframe/knn", this->submap_knn_, 10);
  dlio::declare_param(this, "odom/submap/keyframe/kcv", this->submap_kcv_, 10);
  dlio::declare_param(this, "odom/submap/keyframe/kcc", this->submap_kcc_, 10);

  // Dense map resolution
  dlio::declare_param(this, "map/dense/filtered", this->densemap_filtered_,
                      true);

  // Wait until movement to publish map
  dlio::declare_param(this, "map/waitUntilMove", this->wait_until_move_, false);

  // Crop Box Filter
  dlio::declare_param(this, "odom/preprocessing/cropBoxFilter/size",
                      this->crop_size_, 1.0);

  // Voxel Grid Filter & Depth-Camera LiDAR-Like Preprocessing
  dlio::declare_param(this, "pointcloud/voxelize", this->vf_use_, true);
  dlio::declare_param(this, "odom/preprocessing/voxelFilter/res", this->vf_res_,
                      0.05);
  dlio::declare_param(this, "odom/preprocessing/minRange", this->min_range_,
                      0.0);
  dlio::declare_param(this, "odom/preprocessing/maxRange", this->max_range_,
                      0.0);
  dlio::declare_param(this, "odom/preprocessing/perSourceVoxelRes",
                      this->per_source_voxel_res_, 0.0);
  dlio::declare_param(this, "odom/preprocessing/maxPointsPerScan",
                      this->max_points_per_scan_, 0);

  // Adaptive Parameters
  dlio::declare_param(this, "adaptive", this->adaptive_params_, true);

  // Extrinsics
  std::vector<double> t_default{0., 0., 0.};
  std::vector<double> R_default{1., 0., 0., 0., 1., 0., 0., 0., 1.};

  // center of gravity to imu
  std::vector<double> baselink2imu_t, baselink2imu_R;
  dlio::declare_param(this, "extrinsics/baselink2imu/t", baselink2imu_t,
                      t_default);
  dlio::declare_param(this, "extrinsics/baselink2imu/R", baselink2imu_R,
                      R_default);
  this->extrinsics.baselink2imu.t =
      Eigen::Vector3f(baselink2imu_t[0], baselink2imu_t[1], baselink2imu_t[2]);
  this->extrinsics.baselink2imu
      .R = Eigen::Map<const Eigen::Matrix<float, -1, -1, Eigen::RowMajor>>(
      std::vector<float>(baselink2imu_R.begin(), baselink2imu_R.end()).data(),
      3, 3);
  this->extrinsics.baselink2imu_T = Eigen::Matrix4f::Identity();
  this->extrinsics.baselink2imu_T.block(0, 3, 3, 1) =
      this->extrinsics.baselink2imu.t;
  this->extrinsics.baselink2imu_T.block(0, 0, 3, 3) =
      this->extrinsics.baselink2imu.R;

  // center of gravity to lidar
  std::vector<double> baselink2lidar_t, baselink2lidar_R;
  dlio::declare_param(this, "extrinsics/baselink2lidar/t", baselink2lidar_t,
                      t_default);
  dlio::declare_param(this, "extrinsics/baselink2lidar/R", baselink2lidar_R,
                      R_default);

  this->extrinsics.baselink2lidar.t = Eigen::Vector3f(
      baselink2lidar_t[0], baselink2lidar_t[1], baselink2lidar_t[2]);
  this->extrinsics.baselink2lidar.R =
      Eigen::Map<const Eigen::Matrix<float, -1, -1, Eigen::RowMajor>>(
          std::vector<float>(baselink2lidar_R.begin(), baselink2lidar_R.end())
              .data(),
          3, 3);

  this->extrinsics.baselink2lidar_T = Eigen::Matrix4f::Identity();
  this->extrinsics.baselink2lidar_T.block(0, 3, 3, 1) =
      this->extrinsics.baselink2lidar.t;
  this->extrinsics.baselink2lidar_T.block(0, 0, 3, 3) =
      this->extrinsics.baselink2lidar.R;

  // IMU
  dlio::declare_param(this, "odom/imu/calibration/accel",
                      this->calibrate_accel_, true);
  dlio::declare_param(this, "odom/imu/calibration/gyro", this->calibrate_gyro_,
                      true);
  dlio::declare_param(this, "odom/imu/calibration/time", this->imu_calib_time_,
                      3.0);
  dlio::declare_param(this, "odom/imu/bufferSize", this->imu_buffer_size_,
                      2000);

  std::vector<double> accel_default{0., 0., 0.};
  std::vector<double> prior_accel_bias;
  std::vector<double> gyro_default{0., 0., 0.};
  std::vector<double> prior_gyro_bias;

  dlio::declare_param(this, "odom/imu/approximateGravity", this->gravity_align_,
                      true);
  dlio::declare_param(this, "imu/calibration", this->imu_calibrate_, true);
  dlio::declare_param(this, "imu/intrinsics/accel/bias", prior_accel_bias,
                      accel_default);
  dlio::declare_param(this, "imu/intrinsics/gyro/bias", prior_gyro_bias,
                      gyro_default);

  // scale-misalignment matrix
  std::vector<double> imu_sm_default{1., 0., 0., 0., 1., 0., 0., 0., 1.};
  std::vector<double> imu_sm;

  dlio::declare_param(this, "imu/intrinsics/accel/sm", imu_sm, imu_sm_default);

  if (!this->imu_calibrate_) {
    this->state.b.accel[0] = prior_accel_bias[0];
    this->state.b.accel[1] = prior_accel_bias[1];
    this->state.b.accel[2] = prior_accel_bias[2];
    this->state.b.gyro[0] = prior_gyro_bias[0];
    this->state.b.gyro[1] = prior_gyro_bias[1];
    this->state.b.gyro[2] = prior_gyro_bias[2];
    this->imu_accel_sm_ =
        Eigen::Map<const Eigen::Matrix<float, -1, -1, Eigen::RowMajor>>(
            std::vector<float>(imu_sm.begin(), imu_sm.end()).data(), 3, 3);
  } else {
    this->state.b.accel = Eigen::Vector3f(0., 0., 0.);
    this->state.b.gyro = Eigen::Vector3f(0., 0., 0.);
    this->imu_accel_sm_ = Eigen::Matrix3f::Identity();
  }

  // GICP
  dlio::declare_param(this, "odom/gicp/numThreads", this->num_threads_, 4);
  dlio::declare_param(this, "odom/gicp/minNumPoints",
                      this->gicp_min_num_points_, 100);
  dlio::declare_param(this, "odom/gicp/kCorrespondences",
                      this->gicp_k_correspondences_, 20);
  dlio::declare_param(this, "odom/gicp/maxCorrespondenceDistance",
                      this->gicp_max_corr_dist_,
                      std::sqrt(std::numeric_limits<double>::max()));
  dlio::declare_param(this, "odom/gicp/maxIterations", this->gicp_max_iter_,
                      64);
  dlio::declare_param(this, "odom/gicp/transformationEpsilon",
                      this->gicp_transformation_ep_, 0.0005);
  dlio::declare_param(this, "odom/gicp/rotationEpsilon",
                      this->gicp_rotation_ep_, 0.0005);
  dlio::declare_param(this, "odom/gicp/initLambdaFactor",
                      this->gicp_init_lambda_factor_, 1e-9);

  // Terminal dashboard. A non-positive value disables periodic printing.
  dlio::declare_param(this, "odom/debug/printPeriod", this->debug_print_period_,
                      5.0);

  // Keep the path useful for RViz without serializing an ever-growing message
  // at the LiDAR rate. A non-positive maxPoses keeps the path unbounded.
  dlio::declare_param(this, "odom/path/maxPoses", this->path_max_poses_, 50000);
  dlio::declare_param(this, "odom/path/publishPeriod",
                      this->path_publish_period_, 1.0);

  // Geometric Observer
  dlio::declare_param(this, "odom/geo/Kp", this->geo_Kp_, 1.0);
  dlio::declare_param(this, "odom/geo/Kv", this->geo_Kv_, 1.0);
  dlio::declare_param(this, "odom/geo/Kq", this->geo_Kq_, 1.0);
  dlio::declare_param(this, "odom/geo/Kab", this->geo_Kab_, 1.0);
  dlio::declare_param(this, "odom/geo/Kgb", this->geo_Kgb_, 1.0);
  dlio::declare_param(this, "odom/geo/abias_max", this->geo_abias_max_, 1.0);
  dlio::declare_param(this, "odom/geo/gbias_max", this->geo_gbias_max_, 1.0);
}

void dlio::OdomNode::start() {

  printf("\033[2J\033[1;1H");
  std::cout
      << std::endl
      << "+-------------------------------------------------------------------+"
      << std::endl;
  std::cout << "|               Direct LiDAR-Inertial Odometry v"
            << this->version_ << "               |" << std::endl;
  std::cout
      << "+-------------------------------------------------------------------+"
      << std::endl;
}

void dlio::OdomNode::publishPose() {

  State state_snapshot;
  rclcpp::Time imu_stamp_snapshot;
  {
    std::lock_guard<std::mutex> state_lock(this->geo.mtx);
    state_snapshot = this->state;
    imu_stamp_snapshot = this->imu_stamp;
  }

  // nav_msgs::msg::Odometry
  this->odom_ros.header.stamp = imu_stamp_snapshot;
  this->odom_ros.header.frame_id = this->odom_frame;
  this->odom_ros.child_frame_id = this->baselink_frame;

  this->odom_ros.pose.pose.position.x = state_snapshot.p[0];
  this->odom_ros.pose.pose.position.y = state_snapshot.p[1];
  this->odom_ros.pose.pose.position.z = state_snapshot.p[2];

  this->odom_ros.pose.pose.orientation.w = state_snapshot.q.w();
  this->odom_ros.pose.pose.orientation.x = state_snapshot.q.x();
  this->odom_ros.pose.pose.orientation.y = state_snapshot.q.y();
  this->odom_ros.pose.pose.orientation.z = state_snapshot.q.z();

  this->odom_ros.twist.twist.linear.x = state_snapshot.v.lin.w[0];
  this->odom_ros.twist.twist.linear.y = state_snapshot.v.lin.w[1];
  this->odom_ros.twist.twist.linear.z = state_snapshot.v.lin.w[2];

  this->odom_ros.twist.twist.angular.x = state_snapshot.v.ang.b[0];
  this->odom_ros.twist.twist.angular.y = state_snapshot.v.ang.b[1];
  this->odom_ros.twist.twist.angular.z = state_snapshot.v.ang.b[2];

  this->odom_pub->publish(this->odom_ros);

  // geometry_msgs::msg::PoseStamped
  this->pose_ros.header.stamp = imu_stamp_snapshot;
  this->pose_ros.header.frame_id = this->odom_frame;

  this->pose_ros.pose.position.x = state_snapshot.p[0];
  this->pose_ros.pose.position.y = state_snapshot.p[1];
  this->pose_ros.pose.position.z = state_snapshot.p[2];

  this->pose_ros.pose.orientation.w = state_snapshot.q.w();
  this->pose_ros.pose.orientation.x = state_snapshot.q.x();
  this->pose_ros.pose.orientation.y = state_snapshot.q.y();
  this->pose_ros.pose.orientation.z = state_snapshot.q.z();

  this->pose_pub->publish(this->pose_ros);
}

void dlio::OdomNode::publishToROS(
    pcl::PointCloud<PointType>::ConstPtr published_cloud,
    Eigen::Matrix4f T_cloud) {
  this->publishCloud(published_cloud, T_cloud);

  State state_snapshot;
  rclcpp::Time imu_stamp_snapshot;
  {
    std::lock_guard<std::mutex> state_lock(this->geo.mtx);
    state_snapshot = this->state;
    imu_stamp_snapshot = this->imu_stamp;
  }

  // nav_msgs::msg::Path
  this->path_ros.header.stamp = imu_stamp_snapshot;
  this->path_ros.header.frame_id = this->odom_frame;

  geometry_msgs::msg::PoseStamped p;
  p.header.stamp = imu_stamp_snapshot;
  p.header.frame_id = this->odom_frame;
  p.pose.position.x = state_snapshot.p[0];
  p.pose.position.y = state_snapshot.p[1];
  p.pose.position.z = state_snapshot.p[2];
  p.pose.orientation.w = state_snapshot.q.w();
  p.pose.orientation.x = state_snapshot.q.x();
  p.pose.orientation.y = state_snapshot.q.y();
  p.pose.orientation.z = state_snapshot.q.z();

  this->path_ros.poses.push_back(p);
  if (this->path_max_poses_ > 0 &&
      this->path_ros.poses.size() >
          static_cast<std::size_t>(this->path_max_poses_)) {
    // Trim in chunks to avoid shifting the vector on every new LiDAR frame.
    const std::size_t trim_count = std::min<std::size_t>(
        this->path_ros.poses.size(),
        std::max<std::size_t>(
            1, static_cast<std::size_t>(this->path_max_poses_) / 10));
    this->path_ros.poses.erase(this->path_ros.poses.begin(),
                               this->path_ros.poses.begin() + trim_count);
  }

  const double path_stamp = imu_stamp_snapshot.seconds();
  if (this->path_publish_period_ <= 0. ||
      path_stamp < this->last_path_publish_time_ ||
      path_stamp - this->last_path_publish_time_ >=
          this->path_publish_period_) {
    this->path_pub->publish(this->path_ros);
    this->last_path_publish_time_ = path_stamp;
  }

  // transform: odom to baselink
  geometry_msgs::msg::TransformStamped transformStamped;

  transformStamped.header.stamp = imu_stamp_snapshot;
  transformStamped.header.frame_id = this->odom_frame;
  transformStamped.child_frame_id = this->baselink_frame;

  transformStamped.transform.translation.x = state_snapshot.p[0];
  transformStamped.transform.translation.y = state_snapshot.p[1];
  transformStamped.transform.translation.z = state_snapshot.p[2];

  transformStamped.transform.rotation.w = state_snapshot.q.w();
  transformStamped.transform.rotation.x = state_snapshot.q.x();
  transformStamped.transform.rotation.y = state_snapshot.q.y();
  transformStamped.transform.rotation.z = state_snapshot.q.z();

  br->sendTransform(transformStamped);

  // Only broadcast static sensor extrinsics when explicitly requested and
  // child frames differ from baselink (avoids TF loops/conflicts with URDF).
  if (this->publish_extrinsic_tf_ && this->imu_frame != this->baselink_frame) {
    // transform: baselink to imu
    transformStamped.header.stamp = imu_stamp_snapshot;
    transformStamped.header.frame_id = this->baselink_frame;
    transformStamped.child_frame_id = this->imu_frame;

    transformStamped.transform.translation.x =
        this->extrinsics.baselink2imu.t[0];
    transformStamped.transform.translation.y =
        this->extrinsics.baselink2imu.t[1];
    transformStamped.transform.translation.z =
        this->extrinsics.baselink2imu.t[2];

    Eigen::Quaternionf q(this->extrinsics.baselink2imu.R);
    transformStamped.transform.rotation.w = q.w();
    transformStamped.transform.rotation.x = q.x();
    transformStamped.transform.rotation.y = q.y();
    transformStamped.transform.rotation.z = q.z();

    br->sendTransform(transformStamped);
  }

  if (this->publish_extrinsic_tf_ &&
      this->lidar_frame != this->baselink_frame) {
    // transform: baselink to lidar
    transformStamped.header.stamp = imu_stamp_snapshot;
    transformStamped.header.frame_id = this->baselink_frame;
    transformStamped.child_frame_id = this->lidar_frame;

    transformStamped.transform.translation.x =
        this->extrinsics.baselink2lidar.t[0];
    transformStamped.transform.translation.y =
        this->extrinsics.baselink2lidar.t[1];
    transformStamped.transform.translation.z =
        this->extrinsics.baselink2lidar.t[2];

    Eigen::Quaternionf qq(this->extrinsics.baselink2lidar.R);
    transformStamped.transform.rotation.w = qq.w();
    transformStamped.transform.rotation.x = qq.x();
    transformStamped.transform.rotation.y = qq.y();
    transformStamped.transform.rotation.z = qq.z();

    br->sendTransform(transformStamped);
  }
}

void dlio::OdomNode::publishCloud(
    pcl::PointCloud<PointType>::ConstPtr published_cloud,
    Eigen::Matrix4f T_cloud) {

  if (this->deskewed_pub->get_subscription_count() == 0) {
    return;
  }

  if (this->wait_until_move_) {
    if (this->length_traversed < 0.1) {
      return;
    }
  }

  pcl::PointCloud<PointType>::Ptr deskewed_scan_t_ =
      std::make_shared<pcl::PointCloud<PointType>>();

  pcl::transformPointCloud(*published_cloud, *deskewed_scan_t_, T_cloud);

  // published deskewed cloud
  sensor_msgs::msg::PointCloud2 deskewed_ros;
  pcl::toROSMsg(*deskewed_scan_t_, deskewed_ros);
  deskewed_ros.header.stamp = this->scan_header_stamp;
  deskewed_ros.header.frame_id = this->odom_frame;
  this->deskewed_pub->publish(deskewed_ros);
}

void dlio::OdomNode::publishKeyframe(
    std::pair<std::pair<Eigen::Vector3f, Eigen::Quaternionf>,
              pcl::PointCloud<PointType>::ConstPtr>
        kf,
    rclcpp::Time timestamp) {

  // Push back
  geometry_msgs::msg::Pose p;
  p.position.x = kf.first.first[0];
  p.position.y = kf.first.first[1];
  p.position.z = kf.first.first[2];
  p.orientation.w = kf.first.second.w();
  p.orientation.x = kf.first.second.x();
  p.orientation.y = kf.first.second.y();
  p.orientation.z = kf.first.second.z();
  this->kf_pose_ros.poses.push_back(p);

  // Publish
  this->kf_pose_ros.header.stamp = timestamp;
  this->kf_pose_ros.header.frame_id = this->odom_frame;
  this->kf_pose_pub->publish(this->kf_pose_ros);

  // publish keyframe scan for map only when subscribed (saves loopback load)
  if (this->kf_cloud_pub->get_subscription_count() == 0) {
    return;
  }
  if (this->vf_use_) {
    if (kf.second->points.size() == kf.second->width * kf.second->height) {
      sensor_msgs::msg::PointCloud2 keyframe_cloud_ros;
      pcl::toROSMsg(*kf.second, keyframe_cloud_ros);
      keyframe_cloud_ros.header.stamp = timestamp;
      keyframe_cloud_ros.header.frame_id = this->odom_frame;
      this->kf_cloud_pub->publish(keyframe_cloud_ros);
    }
  } else {
    sensor_msgs::msg::PointCloud2 keyframe_cloud_ros;
    pcl::toROSMsg(*kf.second, keyframe_cloud_ros);
    keyframe_cloud_ros.header.stamp = timestamp;
    keyframe_cloud_ros.header.frame_id = this->odom_frame;
    this->kf_cloud_pub->publish(keyframe_cloud_ros);
  }
}

void dlio::OdomNode::getScanFromROS(
    const sensor_msgs::msg::PointCloud2::SharedPtr &pc) {

  pcl::PointCloud<PointType>::Ptr original_scan_ =
      std::make_shared<pcl::PointCloud<PointType>>();
  pcl::fromROSMsg(*pc, *original_scan_);

  // Remove NaNs
  std::vector<int> idx;
  original_scan_->is_dense = false;
  pcl::removeNaNFromPointCloud(*original_scan_, *original_scan_, idx);

  // Optional spherical range filter (useful for depth cameras).
  if (this->min_range_ > 0.0 || this->max_range_ > 0.0) {
    const float min_r2 = static_cast<float>(this->min_range_ * this->min_range_);
    const float max_r2 =
        (this->max_range_ > 0.0)
            ? static_cast<float>(this->max_range_ * this->max_range_)
            : -1.0f;
    pcl::PointCloud<PointType>::Ptr range_filtered =
        std::make_shared<pcl::PointCloud<PointType>>();
    range_filtered->points.reserve(original_scan_->points.size());
    for (const auto &pt : original_scan_->points) {
      const float r2 = pt.x * pt.x + pt.y * pt.y + pt.z * pt.z;
      if (r2 < min_r2 || (max_r2 > 0.0f && r2 > max_r2)) {
        continue;
      }
      range_filtered->points.push_back(pt);
    }
    range_filtered->width =
        static_cast<std::uint32_t>(range_filtered->points.size());
    range_filtered->height = 1;
    range_filtered->is_dense = true;
    original_scan_ = range_filtered;
  }

  // Optional TF2 transform into baselink_frame for single-topic depth cameras.
  if (this->use_tf_extrinsics_ && !original_scan_->empty()) {
    Eigen::Matrix4f T_base_from_src = Eigen::Matrix4f::Identity();
    if (!this->getCachedTransformToBaseLink(pc->header.frame_id,
                                            T_base_from_src)) {
      original_scan_->clear();
    } else if (!T_base_from_src.isIdentity(1e-5f)) {
      pcl::transformPointCloud(*original_scan_, *original_scan_,
                               T_base_from_src);
    }
  }

  // Crop Box Filter
  this->crop.setInputCloud(original_scan_);
  this->crop.filter(*original_scan_);

  this->scan_header_stamp = pc->header.stamp;
  this->original_scan = original_scan_;

  // Sensor detection below reads timing metadata from the first point.  A
  // crop/NaN filter can legitimately produce an empty cloud, so let the
  // caller reject it instead of indexing points[0].
  if (original_scan_->empty()) {
    this->sensor = dlio::SensorType::UNKNOWN;
    return;
  }

  // automatically detect sensor type
  this->sensor = dlio::SensorType::UNKNOWN;
  for (auto &field : pc->fields) {
    if (field.name == "t") {
      this->sensor = dlio::SensorType::OUSTER;
      break;
    } else if (field.name == "time") {
      this->sensor = dlio::SensorType::VELODYNE;
      break;
    } else if (field.name == "timestamp" &&
               original_scan_->points[0].timestamp < 1e14) {
      this->sensor = dlio::SensorType::HESAI;
      break;
    } else if (field.name == "timestamp" &&
               original_scan_->points[0].timestamp > 1e14) {
      this->sensor = dlio::SensorType::LIVOX;
      break;
    }
  }

  if (this->sensor == dlio::SensorType::UNKNOWN) {
    this->deskew_ = false;
  }
}

void dlio::OdomNode::preprocessPoints() {

  // Deskew the original dlio-type scan
  if (this->deskew_) {

    this->deskewPointcloud();

    if (!this->first_valid_scan) {
      return;
    }

  } else {

    this->scan_stamp = rclcpp::Time(this->scan_header_stamp).seconds();

    // don't process scans until IMU data is present
    if (!this->first_valid_scan) {
      bool imu_covers_scan = false;
      {
        std::lock_guard<std::mutex> imu_lock(this->mtx_imu);
        imu_covers_scan = !this->imu_buffer.empty() &&
                          this->scan_stamp > this->imu_buffer.back().stamp;
      }
      if (!imu_covers_scan) {
        return;
      }

      this->first_valid_scan = true;
      this->T_prior = this->T; // assume no motion for the first scan

    } else {

      // IMU prior for second scan onwards
      std::vector<Eigen::Matrix4f, Eigen::aligned_allocator<Eigen::Matrix4f>>
          frames;
      frames = this->integrateImu(
          this->prev_scan_stamp, this->lidarPose.q, this->lidarPose.p,
          this->geo.prev_vel.cast<float>(), {this->scan_stamp});

      if (frames.size() > 0) {
        this->T_prior = frames.back();
      } else {
        this->T_prior = this->T;
      }
    }

    pcl::PointCloud<PointType>::Ptr deskewed_scan_ =
        std::make_shared<pcl::PointCloud<PointType>>();
    const Eigen::Matrix4f T_scan =
        this->use_tf_extrinsics_
            ? this->T_prior
            : (this->T_prior * this->extrinsics.baselink2lidar_T);
    pcl::transformPointCloud(*this->original_scan, *deskewed_scan_, T_scan);
    this->deskewed_scan = deskewed_scan_;
    this->deskew_status = false;
  }

  // Voxel Grid Filter
  if (this->vf_use_) {
    pcl::PointCloud<PointType>::Ptr current_scan_ =
        std::make_shared<pcl::PointCloud<PointType>>(*this->deskewed_scan);
    this->voxel.setInputCloud(current_scan_);
    this->voxel.filter(*current_scan_);
    this->current_scan = current_scan_;
  } else {
    this->current_scan = this->deskewed_scan;
  }
}

void dlio::OdomNode::deskewPointcloud() {

  pcl::PointCloud<PointType>::Ptr deskewed_scan_ =
      std::make_shared<pcl::PointCloud<PointType>>(
          1, this->original_scan->points.size());
  // deskewed_scan_->points.resize(this->original_scan->points.size());
  // individual point timestamps should be relative to this time
  double sweep_ref_time = rclcpp::Time(this->scan_header_stamp).seconds();

  // sort points by timestamp and build list of timestamps
  std::function<bool(const PointType &, const PointType &)> point_time_cmp;
  std::function<bool(boost::range::index_value<PointType &, long>,
                     boost::range::index_value<PointType &, long>)>
      point_time_neq;
  std::function<double(boost::range::index_value<PointType &, long>)>
      extract_point_time;

  if (this->sensor == dlio::SensorType::OUSTER) {

    point_time_cmp = [](const PointType &p1, const PointType &p2) {
      return p1.t < p2.t;
    };
    point_time_neq = [](boost::range::index_value<PointType &, long> p1,
                        boost::range::index_value<PointType &, long> p2) {
      return p1.value().t != p2.value().t;
    };
    extract_point_time =
        [&sweep_ref_time](boost::range::index_value<PointType &, long> pt) {
          return sweep_ref_time + pt.value().t * 1e-9f;
        };

  } else if (this->sensor == dlio::SensorType::VELODYNE) {

    point_time_cmp = [](const PointType &p1, const PointType &p2) {
      return p1.time < p2.time;
    };
    point_time_neq = [](boost::range::index_value<PointType &, long> p1,
                        boost::range::index_value<PointType &, long> p2) {
      return p1.value().time != p2.value().time;
    };
    extract_point_time =
        [&sweep_ref_time](boost::range::index_value<PointType &, long> pt) {
          return sweep_ref_time + pt.value().time;
        };

  } else if (this->sensor == dlio::SensorType::HESAI) {

    point_time_cmp = [](const PointType &p1, const PointType &p2) {
      return p1.timestamp < p2.timestamp;
    };
    point_time_neq = [](boost::range::index_value<PointType &, long> p1,
                        boost::range::index_value<PointType &, long> p2) {
      return p1.value().timestamp != p2.value().timestamp;
    };
    extract_point_time =
        [&sweep_ref_time](boost::range::index_value<PointType &, long> pt) {
          return pt.value().timestamp;
        };
  } else if (this->sensor == dlio::SensorType::LIVOX) {
    point_time_cmp = [](const PointType &p1, const PointType &p2) {
      return p1.timestamp < p2.timestamp;
    };
    point_time_neq = [](boost::range::index_value<PointType &, long> p1,
                        boost::range::index_value<PointType &, long> p2) {
      return p1.value().timestamp != p2.value().timestamp;
    };
    extract_point_time =
        [&sweep_ref_time](boost::range::index_value<PointType &, long> pt) {
          return pt.value().timestamp * 1e-9f;
        };
  }

  // copy points into deskewed_scan_ in order of timestamp
  std::partial_sort_copy(this->original_scan->points.begin(),
                         this->original_scan->points.end(),
                         deskewed_scan_->points.begin(),
                         deskewed_scan_->points.end(), point_time_cmp);

  // filter unique timestamps
  auto points_unique_timestamps =
      deskewed_scan_->points | boost::adaptors::indexed() |
      boost::adaptors::adjacent_filtered(point_time_neq);

  // extract timestamps from points and put them in their own list
  std::vector<double> timestamps;
  std::vector<int> unique_time_indices;

  // compute offset between sweep reference time and first point timestamp
  double offset = 0.0;
  if (this->time_offset_) {
    offset =
        sweep_ref_time - extract_point_time(*points_unique_timestamps.begin());
  }

  // build list of unique timestamps and indices of first point with each
  // timestamp
  for (auto it = points_unique_timestamps.begin();
       it != points_unique_timestamps.end(); it++) {
    timestamps.push_back(extract_point_time(*it) + offset);
    unique_time_indices.push_back(it->index());
  }
  unique_time_indices.push_back(deskewed_scan_->points.size());

  int median_pt_index = timestamps.size() / 2;
  this->scan_stamp =
      timestamps[median_pt_index]; // set this->scan_stamp to the timestamp of
                                   // the median point

  // don't process scans until IMU data is present
  if (!this->first_valid_scan) {
    bool imu_covers_scan = false;
    {
      std::lock_guard<std::mutex> imu_lock(this->mtx_imu);
      imu_covers_scan = !this->imu_buffer.empty() &&
                        this->scan_stamp > this->imu_buffer.back().stamp;
    }
    if (!imu_covers_scan) {
      return;
    }

    this->first_valid_scan = true;
    this->T_prior = this->T; // assume no motion for the first scan
    pcl::transformPointCloud(*deskewed_scan_, *deskewed_scan_,
                             this->T_prior * this->extrinsics.baselink2lidar_T);
    this->deskewed_scan = deskewed_scan_;
    this->deskew_status = true;
    return;
  }

  // IMU prior & deskewing for second scan onwards
  std::vector<Eigen::Matrix4f, Eigen::aligned_allocator<Eigen::Matrix4f>>
      frames;
  frames = this->integrateImu(this->prev_scan_stamp, this->lidarPose.q,
                              this->lidarPose.p,
                              this->geo.prev_vel.cast<float>(), timestamps);
  this->deskew_size =
      frames.size(); // if integration successful, equal to timestamps.size()

  // if there are no frames between the start and end of the sweep
  // that probably means that there's a sync issue
  if (frames.size() != timestamps.size()) {
    RCLCPP_FATAL(this->get_logger(), "Bad time sync between LiDAR and IMU!");

    this->T_prior = this->T;
    pcl::transformPointCloud(*deskewed_scan_, *deskewed_scan_,
                             this->T_prior * this->extrinsics.baselink2lidar_T);
    this->deskewed_scan = deskewed_scan_;
    this->deskew_status = false;
    return;
  }

  // update prior to be the estimated pose at the median time of the scan
  // (corresponds to this->scan_stamp)
  this->T_prior = frames[median_pt_index];

#pragma omp parallel for num_threads(this->num_threads_)
  for (int i = 0; i < timestamps.size(); i++) {

    Eigen::Matrix4f T = frames[i] * this->extrinsics.baselink2lidar_T;

    // transform point to world frame
    for (int k = unique_time_indices[i]; k < unique_time_indices[i + 1]; k++) {
      auto &pt = deskewed_scan_->points[k];
      pt.getVector4fMap()[3] = 1.;
      pt.getVector4fMap() = T * pt.getVector4fMap();
    }
  }

  this->deskewed_scan = deskewed_scan_;
  this->deskew_status = true;
}

void dlio::OdomNode::initializeInputTarget() {

  this->prev_scan_stamp = this->scan_stamp;

  // keep history of keyframes
  this->keyframes.push_back(
      std::make_pair(std::make_pair(this->lidarPose.p, this->lidarPose.q),
                     this->current_scan));
  this->keyframe_timestamps.push_back(this->scan_header_stamp);
  this->keyframe_normals.push_back(this->gicp.getSourceCovariances());
  this->keyframe_transformations.push_back(this->T_corr);
}

void dlio::OdomNode::setInputSource() {
  this->gicp.setInputSource(this->current_scan);
  this->gicp.calculateSourceCovariances();
}

void dlio::OdomNode::initializeDLIO() {

  // Wait for IMU
  if (!this->first_imu_received || !this->imu_calibrated) {
    return;
  }

  this->dlio_initialized = true;
  std::cout << std::endl << " DLIO initialized!" << std::endl;
}

bool dlio::OdomNode::getCachedTransformToBaseLink(
    const std::string &source_frame, Eigen::Matrix4f &T_out) {
  if (source_frame.empty() || source_frame == this->baselink_frame) {
    T_out = Eigen::Matrix4f::Identity();
    return true;
  }

  {
    std::lock_guard<std::mutex> lock(this->tf_cache_mutex_);
    const auto it = this->tf_cache_.find(source_frame);
    if (it != this->tf_cache_.end()) {
      T_out = it->second;
      return true;
    }
  }

  try {
    const auto tf = this->tf_buffer_.lookupTransform(
        this->baselink_frame, source_frame, tf2::TimePointZero);
    Eigen::Quaternionf q(static_cast<float>(tf.transform.rotation.w),
                         static_cast<float>(tf.transform.rotation.x),
                         static_cast<float>(tf.transform.rotation.y),
                         static_cast<float>(tf.transform.rotation.z));
    q.normalize();

    Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
    T.block<3, 3>(0, 0) = q.toRotationMatrix();
    T(0, 3) = static_cast<float>(tf.transform.translation.x);
    T(1, 3) = static_cast<float>(tf.transform.translation.y);
    T(2, 3) = static_cast<float>(tf.transform.translation.z);

    {
      std::lock_guard<std::mutex> lock(this->tf_cache_mutex_);
      this->tf_cache_[source_frame] = T;
    }
    RCLCPP_INFO(this->get_logger(),
                "Cached TF %s -> %s: t=[%.4f, %.4f, %.4f]",
                source_frame.c_str(), this->baselink_frame.c_str(), T(0, 3),
                T(1, 3), T(2, 3));
    T_out = T;
    return true;
  } catch (const tf2::TransformException &ex) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                         "Waiting for TF %s -> %s: %s", source_frame.c_str(),
                         this->baselink_frame.c_str(), ex.what());
    return false;
  }
}

void dlio::OdomNode::callbackMultiPointCloud(
    std::size_t source_idx,
    const sensor_msgs::msg::PointCloud2::SharedPtr pc) {
  if (!pc || pc->data.empty() || pc->point_step == 0) {
    return;
  }

  // Throttle per-source preprocessing to match fusion_rate_ so faster cameras
  // (e.g. 30 Hz streams) don't waste CPU on frames that won't be fused.
  const rclcpp::Time ingest_now = this->now();
  const double min_ingest_period =
      (this->fusion_rate_ > 0.0) ? (0.75 / this->fusion_rate_) : 0.0;
  if (min_ingest_period > 0.0 &&
      this->last_ingest_times_[source_idx].nanoseconds() > 0 &&
      (ingest_now - this->last_ingest_times_[source_idx]).seconds() <
          min_ingest_period) {
    return;
  }
  this->last_ingest_times_[source_idx] = ingest_now;

  std::size_t x_off = 0, y_off = 0, z_off = 0;
  bool has_x = false, has_y = false, has_z = false;
  for (const auto &field : pc->fields) {
    if (field.datatype != sensor_msgs::msg::PointField::FLOAT32) {
      continue;
    }
    if (field.name == "x") {
      x_off = field.offset;
      has_x = true;
    } else if (field.name == "y") {
      y_off = field.offset;
      has_y = true;
    } else if (field.name == "z") {
      z_off = field.offset;
      has_z = true;
    }
  }
  if (!has_x || !has_y || !has_z) {
    return;
  }

  Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
  if (this->use_tf_extrinsics_) {
    if (!this->getCachedTransformToBaseLink(pc->header.frame_id, T)) {
      return;
    }
  }

  const std::size_t num_points =
      static_cast<std::size_t>(pc->width) * static_cast<std::size_t>(pc->height);
  const std::size_t max_off = std::max({x_off, y_off, z_off}) + sizeof(float);
  if (pc->point_step < max_off) {
    return;
  }

  auto cloud = std::make_shared<pcl::PointCloud<PointType>>();
  cloud->points.reserve(std::min<std::size_t>(num_points, 32768));

  const float min_r2 = static_cast<float>(this->min_range_ * this->min_range_);
  const float max_r2 =
      (this->max_range_ > 0.0)
          ? static_cast<float>(this->max_range_ * this->max_range_)
          : -1.0f;
  const uint8_t *base_ptr = pc->data.data();
  const std::size_t data_size = pc->data.size();
  const std::size_t step = pc->point_step;

  for (std::size_t i = 0; i < num_points; ++i) {
    const std::size_t offset = i * step;
    if (offset + max_off > data_size) {
      break;
    }
    float x = 0.0f, y = 0.0f, z = 0.0f;
    std::memcpy(&x, base_ptr + offset + x_off, sizeof(float));
    std::memcpy(&y, base_ptr + offset + y_off, sizeof(float));
    std::memcpy(&z, base_ptr + offset + z_off, sizeof(float));

    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
      continue;
    }

    const float r2 = x * x + y * y + z * z;
    if (r2 < min_r2 || (max_r2 > 0.0f && r2 > max_r2)) {
      continue;
    }

    PointType pt;
    pt.x = T(0, 0) * x + T(0, 1) * y + T(0, 2) * z + T(0, 3);
    pt.y = T(1, 0) * x + T(1, 1) * y + T(1, 2) * z + T(1, 3);
    pt.z = T(2, 0) * x + T(2, 1) * y + T(2, 2) * z + T(2, 3);
    pt.intensity = 0.0f;
    cloud->points.push_back(pt);
  }

  if (cloud->points.empty()) {
    return;
  }

  cloud->width = static_cast<std::uint32_t>(cloud->points.size());
  cloud->height = 1;
  cloud->is_dense = true;

  if (this->per_source_voxel_res_ > 0.0) {
    auto filtered = std::make_shared<pcl::PointCloud<PointType>>();
    pcl::VoxelGrid<PointType> local_vg;
    const float leaf = static_cast<float>(this->per_source_voxel_res_);
    local_vg.setLeafSize(leaf, leaf, leaf);
    local_vg.setInputCloud(cloud);
    local_vg.filter(*filtered);
    cloud = filtered;
  }

  const rclcpp::Time rx_now = this->now();
  rclcpp::Time stamp(pc->header.stamp);
  if (stamp.nanoseconds() <= 0) {
    stamp = rx_now;
  } else if (this->fusion_max_clock_skew_ > 0.0 &&
             std::abs((rx_now - stamp).seconds()) >
                 this->fusion_max_clock_skew_) {
    RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "Clock skew %.3fs detected on source '%s' (> %.2fs); using local "
        "receive timestamp. Sync host clocks with chrony/NTP for best accuracy.",
        (rx_now - stamp).seconds(), this->pointcloud_topics_[source_idx].c_str(),
        this->fusion_max_clock_skew_);
    stamp = rx_now;
  }

  std::lock_guard<std::mutex> lock(this->sources_mutex_);
  auto &slot = this->source_clouds_[source_idx];
  slot.cloud = cloud;
  slot.stamp = stamp;
  slot.rx_time = rx_now;
  slot.seq += 1;
  slot.valid = true;
}

void dlio::OdomNode::callbackMultiSourceFusion() {
  const double then = this->now().seconds();
  const rclcpp::Time now = this->now();

  struct ActiveSource {
    pcl::PointCloud<PointType>::ConstPtr cloud;
    rclcpp::Time stamp;
  };

  std::vector<ActiveSource> active;
  active.reserve(this->source_clouds_.size());
  std::vector<std::uint64_t> snapshot_seqs(this->source_clouds_.size(), 0);
  bool has_new_data = false;
  rclcpp::Time ref_stamp(0, 0, RCL_ROS_TIME);

  {
    std::lock_guard<std::mutex> lock(this->sources_mutex_);
    for (std::size_t i = 0; i < this->source_clouds_.size(); ++i) {
      const auto &slot = this->source_clouds_[i];
      snapshot_seqs[i] = slot.seq;
      if (!slot.valid || !slot.cloud || slot.cloud->empty()) {
        continue;
      }
      const double age = (now - slot.rx_time).seconds();
      if (age > this->fusion_max_age_) {
        continue;
      }
      if (slot.seq != this->last_fused_seqs_[i]) {
        has_new_data = true;
      }
      active.push_back({slot.cloud, slot.stamp});
      if (slot.stamp > ref_stamp) {
        ref_stamp = slot.stamp;
      }
    }
  }

  if (!has_new_data ||
      static_cast<int>(active.size()) < std::max(1, this->fusion_min_sources_)) {
    if (!this->first_valid_scan) {
      RCLCPP_INFO_THROTTLE(
          this->get_logger(), *this->get_clock(), 3000,
          "Waiting for multi-source scans (active=%zu/%d, imu_rx=%s, "
          "imu_cal=%s)...",
          active.size(), std::max(1, this->fusion_min_sources_),
          this->first_imu_received ? "yes" : "no",
          this->imu_calibrated ? "yes" : "no");
    }
    return;
  }

  const double ref_stamp_sec = ref_stamp.seconds();
  if (this->first_valid_scan && ref_stamp_sec <= this->prev_scan_stamp + 1e-4) {
    return;
  }

  this->last_fused_seqs_ = snapshot_seqs;

  // Snapshot vehicle state & IMU coverage bounds for optional rigid motion
  // compensation between non-genlocked cameras.
  Eigen::Quaternionf state_q_snap = Eigen::Quaternionf::Identity();
  Eigen::Vector3f state_p_snap = Eigen::Vector3f::Zero();
  Eigen::Vector3f state_v_snap = Eigen::Vector3f::Zero();
  bool can_motion_comp =
      this->fusion_motion_compensate_ && this->first_valid_scan &&
      this->imu_calibrated;
  double imu_oldest = 0.0;
  double imu_newest = 0.0;
  if (can_motion_comp) {
    {
      std::lock_guard<std::mutex> state_lock(this->geo.mtx);
      state_q_snap = this->state.q;
      state_p_snap = this->state.p;
      state_v_snap = this->state.v.lin.w;
    }
    {
      std::lock_guard<std::mutex> imu_lock(this->mtx_imu);
      if (this->imu_buffer.size() >= 2) {
        imu_oldest = this->imu_buffer.back().stamp;
        imu_newest = this->imu_buffer.front().stamp;
      } else {
        can_motion_comp = false;
      }
    }
  }

  pcl::PointCloud<PointType>::Ptr merged =
      std::make_shared<pcl::PointCloud<PointType>>();
  std::size_t total_pts = 0;
  for (const auto &src : active) {
    total_pts += src.cloud->points.size();
  }
  merged->points.reserve(total_pts);

  for (const auto &src : active) {
    const double src_sec = src.stamp.seconds();
    const double dt_k = ref_stamp_sec - src_sec;
    Eigen::Matrix4f T_ref_from_src = Eigen::Matrix4f::Identity();

    if (can_motion_comp && dt_k > 1e-4 && dt_k < 0.25 &&
        src_sec > imu_oldest && ref_stamp_sec <= imu_newest) {
      auto frames = this->integrateImu(src_sec, state_q_snap, state_p_snap,
                                       state_v_snap, {ref_stamp_sec});
      if (!frames.empty()) {
        Eigen::Matrix4f T_w_src = Eigen::Matrix4f::Identity();
        T_w_src.block<3, 3>(0, 0) = state_q_snap.toRotationMatrix();
        T_w_src.block<3, 1>(0, 3) = state_p_snap;
        T_ref_from_src = frames.back().inverse() * T_w_src;
      }
    }

    if (T_ref_from_src.isIdentity(1e-5f)) {
      merged->points.insert(merged->points.end(), src.cloud->points.begin(),
                            src.cloud->points.end());
    } else {
      for (const auto &pt : src.cloud->points) {
        PointType wp = pt;
        wp.x = T_ref_from_src(0, 0) * pt.x + T_ref_from_src(0, 1) * pt.y +
               T_ref_from_src(0, 2) * pt.z + T_ref_from_src(0, 3);
        wp.y = T_ref_from_src(1, 0) * pt.x + T_ref_from_src(1, 1) * pt.y +
               T_ref_from_src(1, 2) * pt.z + T_ref_from_src(1, 3);
        wp.z = T_ref_from_src(2, 0) * pt.x + T_ref_from_src(2, 1) * pt.y +
               T_ref_from_src(2, 2) * pt.z + T_ref_from_src(2, 3);
        merged->points.push_back(wp);
      }
    }
  }

  merged->width = static_cast<std::uint32_t>(merged->points.size());
  merged->height = 1;
  merged->is_dense = true;

  // Apply near-body crop box in baselink_frame.
  if (this->crop_size_ > 0.0 && !merged->empty()) {
    this->crop.setInputCloud(merged);
    this->crop.filter(*merged);
  }

  // Optional uniform point count cap to bound GICP runtime.
  if (this->max_points_per_scan_ > 0 &&
      static_cast<int>(merged->points.size()) > this->max_points_per_scan_) {
    auto capped = std::make_shared<pcl::PointCloud<PointType>>();
    const std::size_t out_n = static_cast<std::size_t>(this->max_points_per_scan_);
    const std::size_t in_n = merged->points.size();
    capped->points.reserve(out_n);
    for (std::size_t i = 0; i < out_n; ++i) {
      capped->points.push_back(merged->points[(i * in_n) / out_n]);
    }
    capped->width = static_cast<std::uint32_t>(out_n);
    capped->height = 1;
    capped->is_dense = true;
    merged = capped;
  }

  std::unique_lock<decltype(this->main_loop_running_mutex)> lock(
      main_loop_running_mutex);
  this->main_loop_running = true;
  lock.unlock();

  if (this->first_scan_stamp == 0.) {
    this->first_scan_stamp = ref_stamp_sec;
  }

  if (!this->dlio_initialized) {
    this->initializeDLIO();
  }

  this->scan_header_stamp = ref_stamp;
  this->original_scan = merged;
  this->sensor = dlio::SensorType::UNKNOWN;
  this->deskew_ = false;

  this->processCurrentScan(then);
}

void dlio::OdomNode::callbackPointCloud(
    const sensor_msgs::msg::PointCloud2::SharedPtr pc) {

  std::unique_lock<decltype(this->main_loop_running_mutex)> lock(
      main_loop_running_mutex);
  this->main_loop_running = true;
  lock.unlock();

  double then = this->now().seconds();

  if (this->first_scan_stamp == 0.) {
    this->first_scan_stamp = rclcpp::Time(pc->header.stamp).seconds();
  }

  // DLIO Initialization procedures (IMU calib, gravity align)
  if (!this->dlio_initialized) {
    this->initializeDLIO();
  }

  // Convert incoming scan into DLIO format
  this->getScanFromROS(pc);

  this->processCurrentScan(then);
}

void dlio::OdomNode::processCurrentScan(double then) {

  if (this->original_scan->empty()) {
    RCLCPP_WARN(this->get_logger(), "Ignoring an empty point cloud");
    this->finishMainLoop();
    return;
  }

  // Preprocess points
  this->preprocessPoints();

  if (!this->first_valid_scan) {
    this->finishMainLoop();
    return;
  }

  if (this->current_scan->points.size() <= this->gicp_min_num_points_) {
    RCLCPP_FATAL(this->get_logger(), "Low number of points in the cloud!");
    this->finishMainLoop();
    return;
  }

  // Compute Metrics
  this->computeMetrics();

  // Set Adaptive Parameters
  if (this->adaptive_params_) {
    this->setAdaptiveParams();
  }

  // Set new frame as input source
  this->setInputSource();

  // Set initial frame as first keyframe
  if (this->keyframes.size() == 0) {
    this->initializeInputTarget();
    State initial_state;
    {
      std::lock_guard<std::mutex> state_lock(this->geo.mtx);
      initial_state = this->state;
    }
    this->finishMainLoop();
    this->submap_future =
        std::async(std::launch::async, &dlio::OdomNode::buildKeyframesAndSubmap,
                   this, initial_state);
    this->submap_future.wait(); // wait until completion
    return;
  }

  // Get the next pose via IMU + S2M + GEO
  this->getNextPose();

  State state_snapshot;
  {
    std::lock_guard<std::mutex> state_lock(this->geo.mtx);

    // Update current keyframe poses and map from a consistent state.
    this->updateKeyframes();
    state_snapshot = this->state;

    // Update distance incrementally instead of rescanning the full trajectory.
    if (!this->distance_prev_position_initialized) {
      this->distance_prev_position = this->state.p;
      this->distance_prev_position_initialized = true;
    } else {
      const double step = (this->state.p - this->distance_prev_position).norm();
      if (step >= 0.1) {
        this->length_traversed += step;
        this->distance_prev_position = this->state.p;
      }
    }
  }

  // Build keyframe normals and submap if needed (and if we're not already
  // waiting)
  if (this->new_submap_is_ready) {
    this->finishMainLoop();
    this->submap_future =
        std::async(std::launch::async, &dlio::OdomNode::buildKeyframesAndSubmap,
                   this, state_snapshot);
  } else {
    this->finishMainLoop();
  }

  // Update time stamps
  const double scan_dt_actual = this->scan_stamp - this->prev_scan_stamp;
  if (scan_dt_actual > 1e-6) {
    this->lidar_rates.push_back(1. / scan_dt_actual);
    if (this->lidar_rates.size() > 100) {
      this->lidar_rates.erase(this->lidar_rates.begin());
    }
  }
  this->prev_scan_stamp = this->scan_stamp;
  this->elapsed_time = this->scan_stamp - this->first_scan_stamp;

  // Publish stuff to ROS
  pcl::PointCloud<PointType>::ConstPtr published_cloud;
  if (this->densemap_filtered_) {
    published_cloud = this->current_scan;
  } else {
    published_cloud = this->deskewed_scan;
  }
  this->publishToROS(published_cloud, this->T_corr);

  // Update some statistics
  this->comp_times.push_back(this->now().seconds() - then);
  if (this->comp_times.size() > 1000) {
    this->comp_times.erase(this->comp_times.begin(),
                           this->comp_times.begin() + 100);
  }
  this->gicp_hasConverged = this->gicp.hasConverged();

  // Print the terminal dashboard at a bounded rate.
  if (this->debug_print_period_ > 0. &&
      (this->elapsed_time < this->last_debug_print_time_ ||
       this->elapsed_time - this->last_debug_print_time_ >=
           this->debug_print_period_)) {
    this->debug();
    this->last_debug_print_time_ = this->elapsed_time;
  }

  {
    std::lock_guard<std::mutex> state_lock(this->geo.mtx);
    this->geo.first_opt_done = true;
  }
}

void dlio::OdomNode::callbackImu(
    const sensor_msgs::msg::Imu::SharedPtr imu_raw) {

  this->first_imu_received = true;

  sensor_msgs::msg::Imu::SharedPtr imu = this->transformImu(imu_raw);
  {
    std::lock_guard<std::mutex> state_lock(this->geo.mtx);
    this->imu_stamp = imu->header.stamp;
  }
  double imu_stamp_secs = rclcpp::Time(imu->header.stamp).seconds();

  Eigen::Vector3f lin_accel;
  Eigen::Vector3f ang_vel;

  // Get IMU samples
  ang_vel[0] = imu->angular_velocity.x;
  ang_vel[1] = imu->angular_velocity.y;
  ang_vel[2] = imu->angular_velocity.z;

  lin_accel[0] = imu->linear_acceleration.x;
  lin_accel[1] = imu->linear_acceleration.y;
  lin_accel[2] = imu->linear_acceleration.z;

  if (this->first_imu_stamp == 0.) {
    this->first_imu_stamp = imu_stamp_secs;
  }

  // IMU calibration procedure - do for three seconds
  if (!this->imu_calibrated) {

    static int num_samples = 0;
    static Eigen::Vector3f gyro_avg(0., 0., 0.);
    static Eigen::Vector3f accel_avg(0., 0., 0.);
    static bool print = true;

    if ((imu_stamp_secs - this->first_imu_stamp) < this->imu_calib_time_) {

      num_samples++;

      gyro_avg[0] += ang_vel[0];
      gyro_avg[1] += ang_vel[1];
      gyro_avg[2] += ang_vel[2];

      accel_avg[0] += lin_accel[0];
      accel_avg[1] += lin_accel[1];
      accel_avg[2] += lin_accel[2];

      if (print) {
        std::cout << std::endl
                  << " Calibrating IMU for " << this->imu_calib_time_
                  << " seconds... ";
        std::cout.flush();
        print = false;
      }

    } else {

      std::cout << "done" << std::endl << std::endl;

      gyro_avg /= num_samples;
      accel_avg /= num_samples;

      Eigen::Vector3f grav_vec(0., 0., this->gravity_);

      if (this->gravity_align_) {

        // Estimate gravity vector - Only approximate if biases have not been
        // pre-calibrated
        grav_vec = (accel_avg - this->state.b.accel).normalized() *
                   abs(this->gravity_);
        Eigen::Quaternionf grav_q = Eigen::Quaternionf::FromTwoVectors(
            grav_vec, Eigen::Vector3f(0., 0., this->gravity_));

        // set gravity aligned orientation
        this->state.q = grav_q;
        this->T.block(0, 0, 3, 3) = this->state.q.toRotationMatrix();
        this->lidarPose.q = this->state.q;

        // rpy
        auto euler = grav_q.toRotationMatrix().eulerAngles(2, 1, 0);
        double yaw = euler[0] * (180.0 / M_PI);
        double pitch = euler[1] * (180.0 / M_PI);
        double roll = euler[2] * (180.0 / M_PI);

        // use alternate representation if the yaw is smaller
        if (abs(remainder(yaw + 180.0, 360.0)) < abs(yaw)) {
          yaw = remainder(yaw + 180.0, 360.0);
          pitch = remainder(180.0 - pitch, 360.0);
          roll = remainder(roll + 180.0, 360.0);
        }
        std::cout << " Estimated initial attitude:" << std::endl;
        std::cout << "   Roll  [deg]: " << to_string_with_precision(roll, 4)
                  << std::endl;
        std::cout << "   Pitch [deg]: " << to_string_with_precision(pitch, 4)
                  << std::endl;
        std::cout << "   Yaw   [deg]: " << to_string_with_precision(yaw, 4)
                  << std::endl;
        std::cout << std::endl;
      }

      if (this->calibrate_accel_) {

        // subtract gravity from avg accel to get bias
        this->state.b.accel = accel_avg - grav_vec;

        std::cout << " Accel biases [xyz]: "
                  << to_string_with_precision(this->state.b.accel[0], 8) << ", "
                  << to_string_with_precision(this->state.b.accel[1], 8) << ", "
                  << to_string_with_precision(this->state.b.accel[2], 8)
                  << std::endl;
      }

      if (this->calibrate_gyro_) {

        this->state.b.gyro = gyro_avg;

        std::cout << " Gyro biases  [xyz]: "
                  << to_string_with_precision(this->state.b.gyro[0], 8) << ", "
                  << to_string_with_precision(this->state.b.gyro[1], 8) << ", "
                  << to_string_with_precision(this->state.b.gyro[2], 8)
                  << std::endl;
      }

      this->imu_calibrated = true;
    }

  } else {

    double dt = imu_stamp_secs - this->prev_imu_stamp;
    if (dt <= 0.) {
      dt = 1.0 / 200.0;
    }

    // Apply the calibrated bias to the new IMU measurements
    this->imu_meas.stamp = imu_stamp_secs;
    this->imu_meas.dt = dt;
    this->prev_imu_stamp = this->imu_meas.stamp;

    Eigen::Vector3f accel_bias;
    Eigen::Vector3f gyro_bias;
    bool first_opt_done;
    {
      std::lock_guard<std::mutex> state_lock(this->geo.mtx);
      accel_bias = this->state.b.accel;
      gyro_bias = this->state.b.gyro;
      first_opt_done = this->geo.first_opt_done;
    }

    Eigen::Vector3f lin_accel_corrected =
        (this->imu_accel_sm_ * lin_accel) - accel_bias;
    Eigen::Vector3f ang_vel_corrected = ang_vel - gyro_bias;

    this->imu_meas.lin_accel = lin_accel_corrected;
    this->imu_meas.ang_vel = ang_vel_corrected;

    // Store calibrated IMU measurements into imu buffer for manual integration
    // later.
    {
      std::lock_guard<std::mutex> imu_lock(this->mtx_imu);
      this->imu_rates.push_back(1. / dt);
      if (this->imu_rates.size() > 100) {
        this->imu_rates.erase(this->imu_rates.begin());
      }
      this->imu_buffer.push_front(this->imu_meas);
    }

    // Notify the callbackPointCloud thread that IMU data exists for this time
    this->cv_imu_stamp.notify_one();

    if (first_opt_done) {
      // Geometric Observer: Propagate State
      this->propagateState();
    }
  }
}

void dlio::OdomNode::getNextPose() {

  // Check if the new submap is ready to be used
  this->new_submap_is_ready =
      (this->submap_future.wait_for(std::chrono::seconds(0)) ==
       std::future_status::ready);

  if (this->new_submap_is_ready && this->submap_hasChanged) {

    // Set the current global submap as the target cloud
    this->gicp.registerInputTarget(this->submap_cloud);

    // Set submap kdtree
    this->gicp.target_kdtree_ = this->submap_kdtree;

    // Set target cloud's normals as submap normals
    this->gicp.setTargetCovariances(this->submap_normals);

    this->submap_hasChanged = false;
  }

  // Align with current submap with global IMU transformation as initial guess
  pcl::PointCloud<PointType>::Ptr aligned =
      std::make_shared<pcl::PointCloud<PointType>>();
  this->gicp.align(*aligned);

  // Get final transformation in global frame
  this->T_corr =
      this->gicp.getFinalTransformation(); // "correction" transformation
  this->T = this->T_corr * this->T_prior;

  // Update next global pose
  // Both source and target clouds are in the global frame now, so tranformation
  // is global
  this->propagateGICP();

  // Geometric observer update
  this->updateState();
}

bool dlio::OdomNode::imuMeasFromTimeRange(
    double start_time, double end_time,
    std::vector<ImuMeas> &imu_measurements) {

  // Keep the circular buffer locked while locating and copying the requested
  // samples. Returning iterators into the live buffer is unsafe because the
  // IMU callback concurrently pushes new samples at the front.
  std::unique_lock<decltype(this->mtx_imu)> lock(this->mtx_imu);
  while (rclcpp::ok() && (this->imu_buffer.empty() ||
                          this->imu_buffer.front().stamp < end_time)) {
    // Polling with a short timeout lets Ctrl-C terminate even when no further
    // IMU callback arrives to notify this condition variable.
    this->cv_imu_stamp.wait_for(lock, std::chrono::milliseconds(100));
  }

  if (!rclcpp::ok() || this->imu_buffer.empty()) {
    return false;
  }

  auto imu_it = this->imu_buffer.begin();

  auto last_imu_it = imu_it;
  imu_it++;
  while (imu_it != this->imu_buffer.end() && imu_it->stamp >= end_time) {
    last_imu_it = imu_it;
    imu_it++;
  }

  while (imu_it != this->imu_buffer.end() && imu_it->stamp >= start_time) {
    imu_it++;
  }

  if (imu_it == this->imu_buffer.end()) {
    // not enough IMU measurements, return false
    return false;
  }
  imu_it++;

  // Set reverse iterators (to iterate forward in time)
  auto end_imu_it =
      boost::circular_buffer<ImuMeas>::reverse_iterator(last_imu_it);
  auto begin_imu_it = boost::circular_buffer<ImuMeas>::reverse_iterator(imu_it);

  imu_measurements.assign(begin_imu_it, end_imu_it);

  return imu_measurements.size() >= 2;
}

std::vector<Eigen::Matrix4f, Eigen::aligned_allocator<Eigen::Matrix4f>>
dlio::OdomNode::integrateImu(double start_time, Eigen::Quaternionf q_init,
                             Eigen::Vector3f p_init, Eigen::Vector3f v_init,
                             const std::vector<double> &sorted_timestamps) {

  const std::vector<Eigen::Matrix4f, Eigen::aligned_allocator<Eigen::Matrix4f>>
      empty;

  if (sorted_timestamps.empty() || start_time > sorted_timestamps.front()) {
    // invalid input, return empty vector
    return empty;
  }

  std::vector<ImuMeas> imu_measurements;
  if (this->imuMeasFromTimeRange(start_time, sorted_timestamps.back(),
                                 imu_measurements) == false) {
    // not enough IMU measurements, return empty vector
    return empty;
  }

  // Backwards integration to find pose at first IMU sample
  const ImuMeas &f1 = imu_measurements[0];
  const ImuMeas &f2 = imu_measurements[1];

  // Time between first two IMU samples
  double dt = f2.dt;

  // Time between first IMU sample and start_time
  double idt = start_time - f1.stamp;

  // Angular acceleration between first two IMU samples
  Eigen::Vector3f alpha_dt = f2.ang_vel - f1.ang_vel;
  Eigen::Vector3f alpha = alpha_dt / dt;

  // Average angular velocity (reversed) between first IMU sample and start_time
  Eigen::Vector3f omega_i = -(f1.ang_vel + 0.5 * alpha * idt);

  // Set q_init to orientation at first IMU sample
  q_init = Eigen::Quaternionf(
      q_init.w() - 0.5 *
                       (q_init.x() * omega_i[0] + q_init.y() * omega_i[1] +
                        q_init.z() * omega_i[2]) *
                       idt,
      q_init.x() + 0.5 *
                       (q_init.w() * omega_i[0] - q_init.z() * omega_i[1] +
                        q_init.y() * omega_i[2]) *
                       idt,
      q_init.y() + 0.5 *
                       (q_init.z() * omega_i[0] + q_init.w() * omega_i[1] -
                        q_init.x() * omega_i[2]) *
                       idt,
      q_init.z() + 0.5 *
                       (q_init.x() * omega_i[1] - q_init.y() * omega_i[0] +
                        q_init.w() * omega_i[2]) *
                       idt);
  q_init.normalize();

  // Average angular velocity between first two IMU samples
  Eigen::Vector3f omega = f1.ang_vel + 0.5 * alpha_dt;

  // Orientation at second IMU sample
  Eigen::Quaternionf q2(
      q_init.w() - 0.5 *
                       (q_init.x() * omega[0] + q_init.y() * omega[1] +
                        q_init.z() * omega[2]) *
                       dt,
      q_init.x() + 0.5 *
                       (q_init.w() * omega[0] - q_init.z() * omega[1] +
                        q_init.y() * omega[2]) *
                       dt,
      q_init.y() + 0.5 *
                       (q_init.z() * omega[0] + q_init.w() * omega[1] -
                        q_init.x() * omega[2]) *
                       dt,
      q_init.z() + 0.5 *
                       (q_init.x() * omega[1] - q_init.y() * omega[0] +
                        q_init.w() * omega[2]) *
                       dt);
  q2.normalize();

  // Acceleration at first IMU sample
  Eigen::Vector3f a1 = q_init._transformVector(f1.lin_accel);
  a1[2] -= this->gravity_;

  // Acceleration at second IMU sample
  Eigen::Vector3f a2 = q2._transformVector(f2.lin_accel);
  a2[2] -= this->gravity_;

  // Jerk between first two IMU samples
  Eigen::Vector3f j = (a2 - a1) / dt;

  // Set v_init to velocity at first IMU sample (go backwards from start_time)
  v_init -= a1 * idt + 0.5 * j * idt * idt;

  // Set p_init to position at first IMU sample (go backwards from start_time)
  p_init -=
      v_init * idt + 0.5 * a1 * idt * idt + (1 / 6.) * j * idt * idt * idt;

  return this->integrateImuInternal(q_init, p_init, v_init, sorted_timestamps,
                                    imu_measurements);
}

std::vector<Eigen::Matrix4f, Eigen::aligned_allocator<Eigen::Matrix4f>>
dlio::OdomNode::integrateImuInternal(
    Eigen::Quaternionf q_init, Eigen::Vector3f p_init, Eigen::Vector3f v_init,
    const std::vector<double> &sorted_timestamps,
    const std::vector<ImuMeas> &imu_measurements) {

  std::vector<Eigen::Matrix4f, Eigen::aligned_allocator<Eigen::Matrix4f>>
      imu_se3;

  // Initialization
  Eigen::Quaternionf q = q_init;
  Eigen::Vector3f p = p_init;
  Eigen::Vector3f v = v_init;
  Eigen::Vector3f a = q._transformVector(imu_measurements.front().lin_accel);
  a[2] -= this->gravity_;

  // Iterate over IMU measurements and timestamps
  auto stamp_it = sorted_timestamps.begin();

  for (std::size_t i = 1; i < imu_measurements.size(); ++i) {

    const ImuMeas &f0 = imu_measurements[i - 1];
    const ImuMeas &f = imu_measurements[i];

    // Time between IMU samples
    double dt = f.dt;

    // Angular acceleration
    Eigen::Vector3f alpha_dt = f.ang_vel - f0.ang_vel;
    Eigen::Vector3f alpha = alpha_dt / dt;

    // Average angular velocity
    Eigen::Vector3f omega = f0.ang_vel + 0.5 * alpha_dt;

    // Orientation
    q = Eigen::Quaternionf(
        q.w() -
            0.5 * (q.x() * omega[0] + q.y() * omega[1] + q.z() * omega[2]) * dt,
        q.x() +
            0.5 * (q.w() * omega[0] - q.z() * omega[1] + q.y() * omega[2]) * dt,
        q.y() +
            0.5 * (q.z() * omega[0] + q.w() * omega[1] - q.x() * omega[2]) * dt,
        q.z() + 0.5 * (q.x() * omega[1] - q.y() * omega[0] + q.w() * omega[2]) *
                    dt);
    q.normalize();

    // Acceleration
    Eigen::Vector3f a0 = a;
    a = q._transformVector(f.lin_accel);
    a[2] -= this->gravity_;

    // Jerk
    Eigen::Vector3f j_dt = a - a0;
    Eigen::Vector3f j = j_dt / dt;

    // Interpolate for given timestamps
    while (stamp_it != sorted_timestamps.end() && *stamp_it <= f.stamp) {
      // Time between previous IMU sample and given timestamp
      double idt = *stamp_it - f0.stamp;

      // Average angular velocity
      Eigen::Vector3f omega_i = f0.ang_vel + 0.5 * alpha * idt;

      // Orientation
      Eigen::Quaternionf q_i(
          q.w() - 0.5 *
                      (q.x() * omega_i[0] + q.y() * omega_i[1] +
                       q.z() * omega_i[2]) *
                      idt,
          q.x() + 0.5 *
                      (q.w() * omega_i[0] - q.z() * omega_i[1] +
                       q.y() * omega_i[2]) *
                      idt,
          q.y() + 0.5 *
                      (q.z() * omega_i[0] + q.w() * omega_i[1] -
                       q.x() * omega_i[2]) *
                      idt,
          q.z() + 0.5 *
                      (q.x() * omega_i[1] - q.y() * omega_i[0] +
                       q.w() * omega_i[2]) *
                      idt);
      q_i.normalize();

      // Position
      Eigen::Vector3f p_i =
          p + v * idt + 0.5 * a0 * idt * idt + (1 / 6.) * j * idt * idt * idt;

      // Transformation
      Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
      T.block(0, 0, 3, 3) = q_i.toRotationMatrix();
      T.block(0, 3, 3, 1) = p_i;

      imu_se3.push_back(T);

      stamp_it++;
    }

    // Position
    p += v * dt + 0.5 * a0 * dt * dt + (1 / 6.) * j_dt * dt * dt;

    // Velocity
    v += a0 * dt + 0.5 * j_dt * dt;
  }

  return imu_se3;
}

void dlio::OdomNode::propagateGICP() {

  this->lidarPose.p << this->T(0, 3), this->T(1, 3), this->T(2, 3);

  Eigen::Matrix3f rotSO3;
  rotSO3 << this->T(0, 0), this->T(0, 1), this->T(0, 2), this->T(1, 0),
      this->T(1, 1), this->T(1, 2), this->T(2, 0), this->T(2, 1), this->T(2, 2);

  Eigen::Quaternionf q(rotSO3);

  // Normalize quaternion
  double norm =
      sqrt(q.w() * q.w() + q.x() * q.x() + q.y() * q.y() + q.z() * q.z());
  q.w() /= norm;
  q.x() /= norm;
  q.y() /= norm;
  q.z() /= norm;
  this->lidarPose.q = q;
}

void dlio::OdomNode::propagateState() {

  // Lock thread to prevent state from being accessed by UpdateState
  std::lock_guard<std::mutex> lock(this->geo.mtx);

  double dt = this->imu_meas.dt;

  Eigen::Quaternionf qhat = this->state.q, omega;
  Eigen::Vector3f world_accel;

  // Transform accel from body to world frame
  world_accel = qhat._transformVector(this->imu_meas.lin_accel);

  // Accel propogation
  this->state.p[0] +=
      this->state.v.lin.w[0] * dt + 0.5 * dt * dt * world_accel[0];
  this->state.p[1] +=
      this->state.v.lin.w[1] * dt + 0.5 * dt * dt * world_accel[1];
  this->state.p[2] += this->state.v.lin.w[2] * dt +
                      0.5 * dt * dt * (world_accel[2] - this->gravity_);

  this->state.v.lin.w[0] += world_accel[0] * dt;
  this->state.v.lin.w[1] += world_accel[1] * dt;
  this->state.v.lin.w[2] += (world_accel[2] - this->gravity_) * dt;
  this->state.v.lin.b =
      this->state.q.toRotationMatrix().inverse() * this->state.v.lin.w;

  // Gyro propogation
  omega.w() = 0;
  omega.vec() = this->imu_meas.ang_vel;
  Eigen::Quaternionf tmp = qhat * omega;
  this->state.q.w() += 0.5 * dt * tmp.w();
  this->state.q.vec() += 0.5 * dt * tmp.vec();

  // Ensure quaternion is properly normalized
  this->state.q.normalize();

  this->state.v.ang.b = this->imu_meas.ang_vel;
  this->state.v.ang.w = this->state.q.toRotationMatrix() * this->state.v.ang.b;
}

void dlio::OdomNode::updateState() {

  // Lock thread to prevent state from being accessed by PropagateState
  std::lock_guard<std::mutex> lock(this->geo.mtx);

  Eigen::Vector3f pin = this->lidarPose.p;
  Eigen::Quaternionf qin = this->lidarPose.q;
  double dt = this->scan_stamp - this->prev_scan_stamp;

  Eigen::Quaternionf qe, qhat, qcorr;
  qhat = this->state.q;

  // Constuct error quaternion
  qe = qhat.conjugate() * qin;

  double sgn = 1.;
  if (qe.w() < 0) {
    sgn = -1;
  }

  // Construct quaternion correction
  qcorr.w() = 1 - abs(qe.w());
  qcorr.vec() = sgn * qe.vec();
  qcorr = qhat * qcorr;

  Eigen::Vector3f err = pin - this->state.p;
  Eigen::Vector3f err_body;

  err_body = qhat.conjugate()._transformVector(err);

  double abias_max = this->geo_abias_max_;
  double gbias_max = this->geo_gbias_max_;

  // Update accel bias
  this->state.b.accel -= dt * this->geo_Kab_ * err_body;
  this->state.b.accel =
      this->state.b.accel.array().min(abias_max).max(-abias_max);

  // Update gyro bias
  this->state.b.gyro[0] -= dt * this->geo_Kgb_ * qe.w() * qe.x();
  this->state.b.gyro[1] -= dt * this->geo_Kgb_ * qe.w() * qe.y();
  this->state.b.gyro[2] -= dt * this->geo_Kgb_ * qe.w() * qe.z();
  this->state.b.gyro =
      this->state.b.gyro.array().min(gbias_max).max(-gbias_max);

  // Update state
  this->state.p += dt * this->geo_Kp_ * err;
  this->state.v.lin.w += dt * this->geo_Kv_ * err;

  this->state.q.w() += dt * this->geo_Kq_ * qcorr.w();
  this->state.q.x() += dt * this->geo_Kq_ * qcorr.x();
  this->state.q.y() += dt * this->geo_Kq_ * qcorr.y();
  this->state.q.z() += dt * this->geo_Kq_ * qcorr.z();
  this->state.q.normalize();

  // store previous pose, orientation, and velocity
  this->geo.prev_p = this->state.p;
  this->geo.prev_q = this->state.q;
  this->geo.prev_vel = this->state.v.lin.w;
}

sensor_msgs::msg::Imu::SharedPtr
dlio::OdomNode::transformImu(const sensor_msgs::msg::Imu::SharedPtr &imu_raw) {

  auto imu = std::make_shared<sensor_msgs::msg::Imu>();

  // Copy header
  imu->header = imu_raw->header;

  double imu_stamp_secs = rclcpp::Time(imu->header.stamp).seconds();
  static double prev_stamp = imu_stamp_secs;
  double dt = imu_stamp_secs - prev_stamp;
  prev_stamp = imu_stamp_secs;

  if (dt <= 0.) {
    dt = 1.0 / 200.0;
  }

  // Transform angular velocity (will be the same on a rigid body, so just
  // rotate to ROS convention)
  Eigen::Vector3f ang_vel(imu_raw->angular_velocity.x,
                          imu_raw->angular_velocity.y,
                          imu_raw->angular_velocity.z);

  Eigen::Vector3f ang_vel_cg = this->extrinsics.baselink2imu.R * ang_vel;

  imu->angular_velocity.x = ang_vel_cg[0];
  imu->angular_velocity.y = ang_vel_cg[1];
  imu->angular_velocity.z = ang_vel_cg[2];

  static Eigen::Vector3f ang_vel_cg_prev = ang_vel_cg;

  // Transform linear acceleration (need to account for component due to
  // translational difference)
  Eigen::Vector3f lin_accel(imu_raw->linear_acceleration.x,
                            imu_raw->linear_acceleration.y,
                            imu_raw->linear_acceleration.z);

  Eigen::Vector3f lin_accel_cg = this->extrinsics.baselink2imu.R * lin_accel;

  lin_accel_cg =
      lin_accel_cg +
      ((ang_vel_cg - ang_vel_cg_prev) / dt)
          .cross(-this->extrinsics.baselink2imu.t) +
      ang_vel_cg.cross(ang_vel_cg.cross(-this->extrinsics.baselink2imu.t));

  ang_vel_cg_prev = ang_vel_cg;

  imu->linear_acceleration.x = lin_accel_cg[0];
  imu->linear_acceleration.y = lin_accel_cg[1];
  imu->linear_acceleration.z = lin_accel_cg[2];

  return imu;
}

void dlio::OdomNode::computeMetrics() {
  this->computeSpaciousness();
  this->computeDensity();
}

void dlio::OdomNode::computeSpaciousness() {

  if (this->original_scan->empty()) {
    return;
  }

  // compute range of points
  std::vector<float> ds;
  ds.reserve(this->original_scan->points.size());

  for (std::size_t i = 0; i < this->original_scan->points.size(); ++i) {
    float d = std::sqrt(pow(this->original_scan->points[i].x, 2) +
                        pow(this->original_scan->points[i].y, 2));
    ds.push_back(d);
  }

  // median
  std::nth_element(ds.begin(), ds.begin() + ds.size() / 2, ds.end());
  float median_curr = ds[ds.size() / 2];
  static float median_prev = median_curr;
  float median_lpf = 0.95 * median_prev + 0.05 * median_curr;
  median_prev = median_lpf;

  // push
  this->metrics.spaciousness.push_back(median_lpf);
  if (this->metrics.spaciousness.size() > 100) {
    this->metrics.spaciousness.erase(this->metrics.spaciousness.begin());
  }
}

void dlio::OdomNode::computeDensity() {

  float density;

  if (!this->geo.first_opt_done) {
    density = 0.;
  } else {
    density = this->gicp.source_density_;
  }

  static float density_prev = density;
  float density_lpf = 0.95 * density_prev + 0.05 * density;
  density_prev = density_lpf;

  this->metrics.density.push_back(density_lpf);
  if (this->metrics.density.size() > 100) {
    this->metrics.density.erase(this->metrics.density.begin());
  }
}

void dlio::OdomNode::computeConvexHull() {

  // at least 4 keyframes for convex hull
  if (this->num_processed_keyframes < 4) {
    return;
  }

  // create a pointcloud with points at keyframes
  pcl::PointCloud<PointType>::Ptr cloud =
      std::make_shared<pcl::PointCloud<PointType>>();

  std::unique_lock<decltype(this->keyframes_mutex)> lock(this->keyframes_mutex);
  for (int i = 0; i < this->num_processed_keyframes; i++) {
    PointType pt;
    pt.x = this->keyframes[i].first.first[0];
    pt.y = this->keyframes[i].first.first[1];
    pt.z = this->keyframes[i].first.first[2];
    cloud->push_back(pt);
  }
  lock.unlock();

  // calculate the convex hull of the point cloud
  this->convex_hull.setInputCloud(cloud);

  // get the indices of the keyframes on the convex hull
  pcl::PointCloud<PointType>::Ptr convex_points =
      std::make_shared<pcl::PointCloud<PointType>>();
  this->convex_hull.reconstruct(*convex_points);

  pcl::PointIndices::Ptr convex_hull_point_idx =
      std::make_shared<pcl::PointIndices>();
  this->convex_hull.getHullPointIndices(*convex_hull_point_idx);

  this->keyframe_convex.clear();
  for (int i = 0; i < convex_hull_point_idx->indices.size(); ++i) {
    this->keyframe_convex.push_back(convex_hull_point_idx->indices[i]);
  }
}

void dlio::OdomNode::computeConcaveHull() {

  // at least 5 keyframes for concave hull
  if (this->num_processed_keyframes < 5) {
    return;
  }

  // create a pointcloud with points at keyframes
  auto cloud = std::make_shared<pcl::PointCloud<PointType>>();

  std::unique_lock<decltype(this->keyframes_mutex)> lock(this->keyframes_mutex);
  for (int i = 0; i < this->num_processed_keyframes; i++) {
    PointType pt;
    pt.x = this->keyframes[i].first.first[0];
    pt.y = this->keyframes[i].first.first[1];
    pt.z = this->keyframes[i].first.first[2];
    cloud->push_back(pt);
  }
  lock.unlock();

  // calculate the concave hull of the point cloud
  this->concave_hull.setInputCloud(cloud);

  // get the indices of the keyframes on the concave hull
  pcl::PointCloud<PointType>::Ptr concave_points =
      std::make_shared<pcl::PointCloud<PointType>>();
  this->concave_hull.reconstruct(*concave_points);

  pcl::PointIndices::Ptr concave_hull_point_idx =
      std::make_shared<pcl::PointIndices>();
  this->concave_hull.getHullPointIndices(*concave_hull_point_idx);

  this->keyframe_concave.clear();
  for (int i = 0; i < concave_hull_point_idx->indices.size(); ++i) {
    this->keyframe_concave.push_back(concave_hull_point_idx->indices[i]);
  }
}

void dlio::OdomNode::updateKeyframes() {

  // calculate difference in pose and rotation to all poses in trajectory
  float closest_d = std::numeric_limits<float>::infinity();
  int closest_idx = 0;
  int keyframes_idx = 0;

  int num_nearby = 0;

  for (const auto &k : this->keyframes) {

    // calculate distance between current pose and pose in keyframes
    float delta_d = sqrt(pow(this->state.p[0] - k.first.first[0], 2) +
                         pow(this->state.p[1] - k.first.first[1], 2) +
                         pow(this->state.p[2] - k.first.first[2], 2));

    // count the number nearby current pose
    if (delta_d <= this->keyframe_thresh_dist_ * 1.5) {
      ++num_nearby;
    }

    // store into variable
    if (delta_d < closest_d) {
      closest_d = delta_d;
      closest_idx = keyframes_idx;
    }

    keyframes_idx++;
  }

  // get closest pose and corresponding rotation
  Eigen::Vector3f closest_pose = this->keyframes[closest_idx].first.first;
  Eigen::Quaternionf closest_pose_r = this->keyframes[closest_idx].first.second;

  // calculate distance between current pose and closest pose from above
  float dd = sqrt(pow(this->state.p[0] - closest_pose[0], 2) +
                  pow(this->state.p[1] - closest_pose[1], 2) +
                  pow(this->state.p[2] - closest_pose[2], 2));

  // calculate difference in orientation using SLERP
  Eigen::Quaternionf dq;

  if (this->state.q.dot(closest_pose_r) < 0.) {
    Eigen::Quaternionf lq = closest_pose_r;
    lq.w() *= -1.;
    lq.x() *= -1.;
    lq.y() *= -1.;
    lq.z() *= -1.;
    dq = this->state.q * lq.inverse();
  } else {
    dq = this->state.q * closest_pose_r.inverse();
  }

  double theta_rad =
      2. *
      atan2(sqrt(pow(dq.x(), 2) + pow(dq.y(), 2) + pow(dq.z(), 2)), dq.w());
  double theta_deg = theta_rad * (180.0 / M_PI);

  // update keyframes
  bool newKeyframe = false;

  if (abs(dd) > this->keyframe_thresh_dist_ ||
      abs(theta_deg) > this->keyframe_thresh_rot_) {
    newKeyframe = true;
  }

  if (abs(dd) <= this->keyframe_thresh_dist_) {
    newKeyframe = false;
  }

  if (abs(dd) <= this->keyframe_thresh_dist_ &&
      abs(theta_deg) > this->keyframe_thresh_rot_ && num_nearby <= 1) {
    newKeyframe = true;
  }

  if (newKeyframe) {

    // update keyframe vector
    std::unique_lock<decltype(this->keyframes_mutex)> lock(
        this->keyframes_mutex);
    this->keyframes.push_back(
        std::make_pair(std::make_pair(this->lidarPose.p, this->lidarPose.q),
                       this->current_scan));
    this->keyframe_timestamps.push_back(this->scan_header_stamp);
    this->keyframe_normals.push_back(this->gicp.getSourceCovariances());
    this->keyframe_transformations.push_back(this->T_corr);
    lock.unlock();
  }
}

void dlio::OdomNode::setAdaptiveParams() {

  // Spaciousness
  float sp = this->metrics.spaciousness.back();

  if (sp < 0.5) {
    sp = 0.5;
  }
  if (sp > 5.0) {
    sp = 5.0;
  }

  this->keyframe_thresh_dist_ = sp;

  // Density
  float den = this->metrics.density.back();

  if (den < 0.5 * this->gicp_max_corr_dist_) {
    den = 0.5 * this->gicp_max_corr_dist_;
  }
  if (den > 2.0 * this->gicp_max_corr_dist_) {
    den = 2.0 * this->gicp_max_corr_dist_;
  }

  if (sp < 5.0) {
    den = 0.5 * this->gicp_max_corr_dist_;
  };
  if (sp > 5.0) {
    den = 2.0 * this->gicp_max_corr_dist_;
  };

  this->gicp.setMaxCorrespondenceDistance(den);

  // Concave hull alpha
  this->concave_hull.setAlpha(this->keyframe_thresh_dist_);
}

void dlio::OdomNode::pushSubmapIndices(std::vector<float> dists, int k,
                                       std::vector<int> frames) {

  // make sure dists is not empty
  if (!dists.size()) {
    return;
  }

  // maintain max heap of at most k elements
  std::priority_queue<float> pq;

  for (auto d : dists) {
    if (pq.size() >= k && pq.top() > d) {
      pq.push(d);
      pq.pop();
    } else if (pq.size() < k) {
      pq.push(d);
    }
  }

  // get the kth smallest element, which should be at the top of the heap
  float kth_element = pq.top();

  // get all elements smaller or equal to the kth smallest element
  for (int i = 0; i < dists.size(); ++i) {
    if (dists[i] <= kth_element)
      this->submap_kf_idx_curr.push_back(frames[i]);
  }
}

void dlio::OdomNode::buildSubmap(State vehicle_state) {

  // clear vector of keyframe indices to use for submap
  this->submap_kf_idx_curr.clear();

  // calculate distance between current pose and poses in keyframe set
  std::unique_lock<decltype(this->keyframes_mutex)> lock(this->keyframes_mutex);
  std::vector<float> ds;
  std::vector<int> keyframe_nn;
  for (int i = 0; i < this->num_processed_keyframes; i++) {
    float d =
        sqrt(pow(vehicle_state.p[0] - this->keyframes[i].first.first[0], 2) +
             pow(vehicle_state.p[1] - this->keyframes[i].first.first[1], 2) +
             pow(vehicle_state.p[2] - this->keyframes[i].first.first[2], 2));
    ds.push_back(d);
    keyframe_nn.push_back(i);
  }
  lock.unlock();

  // get indices for top K nearest neighbor keyframe poses
  this->pushSubmapIndices(ds, this->submap_knn_, keyframe_nn);

  // get convex hull indices
  this->computeConvexHull();

  // get distances for each keyframe on convex hull
  std::vector<float> convex_ds;
  for (const auto &c : this->keyframe_convex) {
    convex_ds.push_back(ds[c]);
  }

  // get indices for top kNN for convex hull
  this->pushSubmapIndices(convex_ds, this->submap_kcv_, this->keyframe_convex);

  // get concave hull indices
  this->computeConcaveHull();

  // get distances for each keyframe on concave hull
  std::vector<float> concave_ds;
  for (const auto &c : this->keyframe_concave) {
    concave_ds.push_back(ds[c]);
  }

  // get indices for top kNN for concave hull
  this->pushSubmapIndices(concave_ds, this->submap_kcc_,
                          this->keyframe_concave);

  // sort current and previous submap kf list of indices
  std::sort(this->submap_kf_idx_curr.begin(), this->submap_kf_idx_curr.end());
  std::sort(this->submap_kf_idx_prev.begin(), this->submap_kf_idx_prev.end());

  // remove duplicate indices
  auto last = std::unique(this->submap_kf_idx_curr.begin(),
                          this->submap_kf_idx_curr.end());
  this->submap_kf_idx_curr.erase(last, this->submap_kf_idx_curr.end());

  // check if submap has changed from previous iteration
  if (this->submap_kf_idx_curr != this->submap_kf_idx_prev) {

    this->submap_hasChanged = true;

    // Pause to prevent stealing resources from the main loop if it is running.
    this->pauseSubmapBuildIfNeeded();

    // reinitialize submap cloud and normals
    pcl::PointCloud<PointType>::Ptr submap_cloud_ =
        std::make_shared<pcl::PointCloud<PointType>>();
    std::shared_ptr<nano_gicp::CovarianceList> submap_normals_(
        std::make_shared<nano_gicp::CovarianceList>());

    for (auto k : this->submap_kf_idx_curr) {

      // create current submap cloud
      lock.lock();
      *submap_cloud_ += *this->keyframes[k].second;
      lock.unlock();

      // grab corresponding submap cloud's normals
      submap_normals_->insert(std::end(*submap_normals_),
                              std::begin(*(this->keyframe_normals[k])),
                              std::end(*(this->keyframe_normals[k])));
    }

    this->submap_cloud = submap_cloud_;
    this->submap_normals = submap_normals_;

    // Pause to prevent stealing resources from the main loop if it is running.
    this->pauseSubmapBuildIfNeeded();

    this->gicp_temp.setInputTarget(this->submap_cloud);
    this->submap_kdtree = this->gicp_temp.target_kdtree_;

    this->submap_kf_idx_prev = this->submap_kf_idx_curr;
  }
}

void dlio::OdomNode::buildKeyframesAndSubmap(State vehicle_state) {

  // transform the new keyframe(s) and associated covariance list(s)
  std::unique_lock<decltype(this->keyframes_mutex)> lock(this->keyframes_mutex);

  for (int i = this->num_processed_keyframes; i < this->keyframes.size(); i++) {
    pcl::PointCloud<PointType>::ConstPtr raw_keyframe =
        this->keyframes[i].second;
    std::shared_ptr<const nano_gicp::CovarianceList> raw_covariances =
        this->keyframe_normals[i];
    Eigen::Matrix4f T = this->keyframe_transformations[i];
    lock.unlock();

    Eigen::Matrix4d Td = T.cast<double>();

    pcl::PointCloud<PointType>::Ptr transformed_keyframe =
        std::make_shared<pcl::PointCloud<PointType>>();
    pcl::transformPointCloud(*raw_keyframe, *transformed_keyframe, T);

    std::shared_ptr<nano_gicp::CovarianceList> transformed_covariances(
        std::make_shared<nano_gicp::CovarianceList>(raw_covariances->size()));
    std::transform(
        raw_covariances->begin(), raw_covariances->end(),
        transformed_covariances->begin(),
        [&Td](Eigen::Matrix4d cov) { return Td * cov * Td.transpose(); });

    ++this->num_processed_keyframes;

    lock.lock();
    this->keyframes[i].second = transformed_keyframe;
    this->keyframe_normals[i] = transformed_covariances;

    auto keyframe_to_publish = this->keyframes[i];
    auto timestamp_to_publish = this->keyframe_timestamps[i];
    lock.unlock();
    this->publishKeyframe(keyframe_to_publish, timestamp_to_publish);
    lock.lock();
  }

  lock.unlock();

  // Pause to prevent stealing resources from the main loop if it is running.
  this->pauseSubmapBuildIfNeeded();

  this->buildSubmap(vehicle_state);
}

void dlio::OdomNode::pauseSubmapBuildIfNeeded() {
  std::unique_lock<decltype(this->main_loop_running_mutex)> lock(
      this->main_loop_running_mutex);
  this->submap_build_cv.wait(lock, [this] { return !this->main_loop_running; });
}

void dlio::OdomNode::finishMainLoop() {
  {
    std::lock_guard<decltype(this->main_loop_running_mutex)> lock(
        this->main_loop_running_mutex);
    this->main_loop_running = false;
  }
  this->submap_build_cv.notify_all();
}

void dlio::OdomNode::debug() {

  const double length_traversed = this->length_traversed;
  State state_snapshot;
  {
    std::lock_guard<std::mutex> state_lock(this->geo.mtx);
    state_snapshot = this->state;
  }

  std::vector<double> imu_rates_snapshot;
  {
    std::lock_guard<std::mutex> imu_lock(this->mtx_imu);
    imu_rates_snapshot = this->imu_rates;
  }

  // Average computation time
  double avg_comp_time =
      std::accumulate(this->comp_times.begin(), this->comp_times.end(), 0.0) /
      this->comp_times.size();

  // Average sensor rates
  int win_size = 100;
  double avg_imu_rate;
  double avg_lidar_rate;
  if (imu_rates_snapshot.empty()) {
    avg_imu_rate = 0.;
  } else if (imu_rates_snapshot.size() < win_size) {
    avg_imu_rate = std::accumulate(imu_rates_snapshot.begin(),
                                   imu_rates_snapshot.end(), 0.0) /
                   imu_rates_snapshot.size();
  } else {
    avg_imu_rate = std::accumulate(imu_rates_snapshot.end() - win_size,
                                   imu_rates_snapshot.end(), 0.0) /
                   win_size;
  }
  if (this->lidar_rates.empty()) {
    avg_lidar_rate = 0.;
  } else if (this->lidar_rates.size() < win_size) {
    avg_lidar_rate = std::accumulate(this->lidar_rates.begin(),
                                     this->lidar_rates.end(), 0.0) /
                     this->lidar_rates.size();
  } else {
    avg_lidar_rate = std::accumulate(this->lidar_rates.end() - win_size,
                                     this->lidar_rates.end(), 0.0) /
                     win_size;
  }

  // RAM Usage
  double vm_usage = 0.0;
  double resident_set = 0.0;
  std::ifstream stat_stream("/proc/self/stat",
                            std::ios_base::in); // get info from proc directory
  std::string pid, comm, state, ppid, pgrp, session, tty_nr;
  std::string tpgid, flags, minflt, cminflt, majflt, cmajflt;
  std::string utime, stime, cutime, cstime, priority, nice;
  std::string num_threads, itrealvalue, starttime;
  unsigned long vsize;
  long rss;
  stat_stream >> pid >> comm >> state >> ppid >> pgrp >> session >> tty_nr >>
      tpgid >> flags >> minflt >> cminflt >> majflt >> cmajflt >> utime >>
      stime >> cutime >> cstime >> priority >> nice >> num_threads >>
      itrealvalue >> starttime >> vsize >> rss; // don't care about the rest
  stat_stream.close();
  long page_size_kb = sysconf(_SC_PAGE_SIZE) /
                      1024; // for x86-64 is configured to use 2MB pages
  vm_usage = vsize / 1024.0;
  resident_set = rss * page_size_kb;

  // CPU Usage
  struct tms timeSample;
  clock_t now;
  double cpu_percent;
  now = times(&timeSample);
  if (now <= this->lastCPU || timeSample.tms_stime < this->lastSysCPU ||
      timeSample.tms_utime < this->lastUserCPU) {
    cpu_percent = -1.0;
  } else {
    cpu_percent = (timeSample.tms_stime - this->lastSysCPU) +
                  (timeSample.tms_utime - this->lastUserCPU);
    cpu_percent /= (now - this->lastCPU);
    cpu_percent /= this->numProcessors;
    cpu_percent *= 100.;
  }
  this->lastCPU = now;
  this->lastSysCPU = timeSample.tms_stime;
  this->lastUserCPU = timeSample.tms_utime;
  this->cpu_percents.push_back(cpu_percent);
  if (this->cpu_percents.size() > 1000) {
    this->cpu_percents.erase(this->cpu_percents.begin(),
                             this->cpu_percents.begin() + 100);
  }
  double avg_cpu_usage = std::accumulate(this->cpu_percents.begin(),
                                         this->cpu_percents.end(), 0.0) /
                         this->cpu_percents.size();

  // Print to terminal
  printf("\033[2J\033[1;1H");
  fflush(stdout);

  std::cout
      << std::endl
      << "+-------------------------------------------------------------------+"
      << std::endl;
  std::cout << "|               Direct LiDAR-Inertial Odometry v"
            << this->version_ << "               |" << std::endl;
  std::cout
      << "+-------------------------------------------------------------------+"
      << std::endl;

  std::time_t curr_time = this->scan_stamp;
  std::string asc_time = std::asctime(std::localtime(&curr_time));
  asc_time.pop_back();
  std::cout << "| " << std::left << asc_time;
  std::cout << std::right << std::setfill(' ') << std::setw(42)
            << "Elapsed Time: " +
                   to_string_with_precision(this->elapsed_time, 2) + " seconds "
            << "|" << std::endl;

  if (!this->cpu_type.empty()) {
    std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
              << this->cpu_type + " x " + std::to_string(this->numProcessors)
              << "|" << std::endl;
  }

  if (this->sensor == dlio::SensorType::OUSTER) {
    std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
              << "Sensor Rates: Ouster @ " +
                     to_string_with_precision(avg_lidar_rate, 2) +
                     " Hz, IMU @ " + to_string_with_precision(avg_imu_rate, 2) +
                     " Hz"
              << "|" << std::endl;
  } else if (this->sensor == dlio::SensorType::VELODYNE) {
    std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
              << "Sensor Rates: Velodyne @ " +
                     to_string_with_precision(avg_lidar_rate, 2) +
                     " Hz, IMU @ " + to_string_with_precision(avg_imu_rate, 2) +
                     " Hz"
              << "|" << std::endl;
  } else if (this->sensor == dlio::SensorType::HESAI) {
    std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
              << "Sensor Rates: Hesai @ " +
                     to_string_with_precision(avg_lidar_rate, 2) +
                     " Hz, IMU @ " + to_string_with_precision(avg_imu_rate, 2) +
                     " Hz"
              << "|" << std::endl;
  } else if (this->sensor == dlio::SensorType::LIVOX) {
    std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
              << "Sensor Rates: Livox @ " +
                     to_string_with_precision(avg_lidar_rate, 2) +
                     " Hz, IMU @ " + to_string_with_precision(avg_imu_rate, 2) +
                     " Hz"
              << "|" << std::endl;
  } else {
    std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
              << "Sensor Rates: Unknown LiDAR @ " +
                     to_string_with_precision(avg_lidar_rate, 2) +
                     " Hz, IMU @ " + to_string_with_precision(avg_imu_rate, 2) +
                     " Hz"
              << "|" << std::endl;
  }

  std::cout
      << "|===================================================================|"
      << std::endl;

  std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
            << "Position     {W}  [xyz] :: " +
                   to_string_with_precision(state_snapshot.p[0], 4) + " " +
                   to_string_with_precision(state_snapshot.p[1], 4) + " " +
                   to_string_with_precision(state_snapshot.p[2], 4)
            << "|" << std::endl;
  std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
            << "Orientation  {W} [wxyz] :: " +
                   to_string_with_precision(state_snapshot.q.w(), 4) + " " +
                   to_string_with_precision(state_snapshot.q.x(), 4) + " " +
                   to_string_with_precision(state_snapshot.q.y(), 4) + " " +
                   to_string_with_precision(state_snapshot.q.z(), 4)
            << "|" << std::endl;
  std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
            << "Lin Velocity {B}  [xyz] :: " +
                   to_string_with_precision(state_snapshot.v.lin.b[0], 4) +
                   " " +
                   to_string_with_precision(state_snapshot.v.lin.b[1], 4) +
                   " " + to_string_with_precision(state_snapshot.v.lin.b[2], 4)
            << "|" << std::endl;
  std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
            << "Ang Velocity {B}  [xyz] :: " +
                   to_string_with_precision(state_snapshot.v.ang.b[0], 4) +
                   " " +
                   to_string_with_precision(state_snapshot.v.ang.b[1], 4) +
                   " " + to_string_with_precision(state_snapshot.v.ang.b[2], 4)
            << "|" << std::endl;
  std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
            << "Accel Bias        [xyz] :: " +
                   to_string_with_precision(state_snapshot.b.accel[0], 8) +
                   " " +
                   to_string_with_precision(state_snapshot.b.accel[1], 8) +
                   " " + to_string_with_precision(state_snapshot.b.accel[2], 8)
            << "|" << std::endl;
  std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
            << "Gyro Bias         [xyz] :: " +
                   to_string_with_precision(state_snapshot.b.gyro[0], 8) + " " +
                   to_string_with_precision(state_snapshot.b.gyro[1], 8) + " " +
                   to_string_with_precision(state_snapshot.b.gyro[2], 8)
            << "|" << std::endl;

  std::cout
      << "|                                                                   |"
      << std::endl;

  std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
            << "Distance Traveled  :: " +
                   to_string_with_precision(length_traversed, 4) + " meters"
            << "|" << std::endl;
  std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
            << "Distance to Origin :: " +
                   to_string_with_precision(
                       sqrt(pow(state_snapshot.p[0] - this->origin[0], 2) +
                            pow(state_snapshot.p[1] - this->origin[1], 2) +
                            pow(state_snapshot.p[2] - this->origin[2], 2)),
                       4) +
                   " meters"
            << "|" << std::endl;
  std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
            << "Registration       :: keyframes: " +
                   std::to_string(this->keyframes.size()) + ", " +
                   "deskewed points: " + std::to_string(this->deskew_size)
            << "|" << std::endl;
  std::cout
      << "|                                                                   |"
      << std::endl;

  std::cout << std::right << std::setprecision(2) << std::fixed;
  std::cout << "| Computation Time :: " << std::setfill(' ') << std::setw(6)
            << this->comp_times.back() * 1000.
            << " ms    // Avg: " << std::setw(6) << avg_comp_time * 1000.
            << " / Max: " << std::setw(6)
            << *std::max_element(this->comp_times.begin(),
                                 this->comp_times.end()) *
                   1000.
            << "     |" << std::endl;
  std::cout << "| Cores Utilized   :: " << std::setfill(' ') << std::setw(6)
            << (cpu_percent / 100.) * this->numProcessors
            << " cores // Avg: " << std::setw(6)
            << (avg_cpu_usage / 100.) * this->numProcessors
            << " / Max: " << std::setw(6)
            << (*std::max_element(this->cpu_percents.begin(),
                                  this->cpu_percents.end()) /
                100.) *
                   this->numProcessors
            << "     |" << std::endl;
  std::cout << "| CPU Load         :: " << std::setfill(' ') << std::setw(6)
            << cpu_percent << " %     // Avg: " << std::setw(6) << avg_cpu_usage
            << " / Max: " << std::setw(6)
            << *std::max_element(this->cpu_percents.begin(),
                                 this->cpu_percents.end())
            << "     |" << std::endl;
  std::cout << "| " << std::left << std::setfill(' ') << std::setw(66)
            << "RAM Allocation   :: " +
                   to_string_with_precision(resident_set / 1000., 2) + " MB"
            << "|" << std::endl;

  std::cout
      << "+-------------------------------------------------------------------+"
      << std::endl;
}
