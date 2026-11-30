#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Geometry>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace {

constexpr double kGravity = 9.80665;

struct CachedExtrinsic {
  bool valid = false;
  std::string frame_id;
  Eigen::Matrix3d R = Eigen::Matrix3d::Identity();  // source -> target
  Eigen::Vector3d t = Eigen::Vector3d::Zero();      // source origin in target
};

Eigen::Matrix3d extractOrFallbackCovariance(
    const std::array<double, 9> &cov_arr, double default_var, double min_var) {
  Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
  bool invalid = (cov_arr[0] <= 0.0);
  if (!invalid) {
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        const double val = cov_arr[static_cast<std::size_t>(r * 3 + c)];
        if (!std::isfinite(val)) {
          invalid = true;
          break;
        }
        cov(r, c) = val;
      }
      if (invalid) {
        break;
      }
    }
  }

  if (invalid) {
    return Eigen::Matrix3d::Identity() * std::max(default_var, min_var);
  }

  // Symmetrize and enforce minimum diagonal variance floor.
  cov = 0.5 * (cov + cov.transpose());
  for (int i = 0; i < 3; ++i) {
    if (cov(i, i) < min_var) {
      cov(i, i) = min_var;
    }
  }
  return cov;
}

}  // namespace

class DualImuEkfNode : public rclcpp::Node {
public:
  DualImuEkfNode()
      : Node("dual_imu_ekf"), tf_buffer_(this->get_clock()) {
    this->declare_parameter<std::vector<std::string>>(
        "imu_topics",
        {"/zed_01/zed_node/imu/data", "/zed_02/zed_node/imu/data"});
    this->declare_parameter<std::string>("output_topic", "/zed_rig/imu/fused");
    this->declare_parameter<std::string>("target_frame", "base_link");
    this->declare_parameter<double>("publish_rate", 150.0);
    this->declare_parameter<double>("max_publish_rate", 0.0);
    this->declare_parameter<double>("imu_timeout_sec", 0.25);

    // Process noise spectral densities (per second)
    this->declare_parameter<double>("process_noise_gyro", 15.0);
    this->declare_parameter<double>("process_noise_accel", 120.0);
    this->declare_parameter<double>("process_noise_rel_gyro_bias", 1e-6);
    this->declare_parameter<double>("process_noise_rel_accel_bias", 1e-5);

    // Measurement noise defaults and minimum variance floors
    this->declare_parameter<double>("default_gyro_var", 4.0e-4);
    this->declare_parameter<double>("default_accel_var", 2.5e-2);
    this->declare_parameter<double>("min_gyro_var", 1.0e-4);
    this->declare_parameter<double>("min_accel_var", 1.0e-2);
    this->declare_parameter<double>("min_predict_dt", 0.002);

    // Lever-arm compensation & angular acceleration low-pass filter
    this->declare_parameter<bool>("enable_lever_arm_compensation", true);
    this->declare_parameter<double>("ang_accel_lpf_alpha", 0.15);

    // Outlier gating (soft Huber down-weighting + physical sanity limits)
    this->declare_parameter<double>("huber_chi2_threshold", 25.0);
    this->declare_parameter<double>("max_huber_scale", 25.0);
    this->declare_parameter<double>("max_valid_gyro", 35.0);
    this->declare_parameter<double>("max_valid_accel", 80.0);
    this->declare_parameter<int>("warmup_updates", 100);

    // Relative bias clamps
    this->declare_parameter<double>("max_rel_gyro_bias", 0.2);
    this->declare_parameter<double>("max_rel_accel_bias", 1.5);

    // Attitude complementary tilt correction gain
    this->declare_parameter<double>("attitude_gravity_gain", 0.02);

    imu_topics_ = this->get_parameter("imu_topics").as_string_array();
    output_topic_ = this->get_parameter("output_topic").as_string();
    target_frame_ = this->get_parameter("target_frame").as_string();
    publish_rate_ = this->get_parameter("publish_rate").as_double();
    const double legacy_rate =
        this->get_parameter("max_publish_rate").as_double();
    if (publish_rate_ <= 0.0 && legacy_rate > 0.0) {
      publish_rate_ = legacy_rate;
    }
    if (publish_rate_ <= 0.0) {
      publish_rate_ = 150.0;
    }
    imu_timeout_sec_ = this->get_parameter("imu_timeout_sec").as_double();

    q_gyro_ = this->get_parameter("process_noise_gyro").as_double();
    q_accel_ = this->get_parameter("process_noise_accel").as_double();
    q_rel_gyro_bias_ =
        this->get_parameter("process_noise_rel_gyro_bias").as_double();
    q_rel_accel_bias_ =
        this->get_parameter("process_noise_rel_accel_bias").as_double();

    default_gyro_var_ = this->get_parameter("default_gyro_var").as_double();
    default_accel_var_ = this->get_parameter("default_accel_var").as_double();
    min_gyro_var_ = this->get_parameter("min_gyro_var").as_double();
    min_accel_var_ = this->get_parameter("min_accel_var").as_double();
    min_predict_dt_ = this->get_parameter("min_predict_dt").as_double();

    enable_lever_arm_ =
        this->get_parameter("enable_lever_arm_compensation").as_bool();
    ang_accel_lpf_alpha_ =
        std::clamp(this->get_parameter("ang_accel_lpf_alpha").as_double(), 0.01,
                   1.0);

    huber_chi2_ = this->get_parameter("huber_chi2_threshold").as_double();
    max_huber_scale_ = this->get_parameter("max_huber_scale").as_double();
    max_valid_gyro_ = this->get_parameter("max_valid_gyro").as_double();
    max_valid_accel_ = this->get_parameter("max_valid_accel").as_double();
    warmup_updates_ = this->get_parameter("warmup_updates").as_int();

    max_rel_gyro_bias_ = this->get_parameter("max_rel_gyro_bias").as_double();
    max_rel_accel_bias_ =
        this->get_parameter("max_rel_accel_bias").as_double();
    attitude_gravity_gain_ =
        this->get_parameter("attitude_gravity_gain").as_double();

    if (imu_topics_.empty()) {
      throw rclcpp::exceptions::InvalidParameterValueException(
          "imu_topics must contain at least one IMU topic");
    }

    extrinsics_.resize(imu_topics_.size());
    last_rx_time_.resize(imu_topics_.size(), rclcpp::Time(0, 0, RCL_ROS_TIME));
    rx_seen_.resize(imu_topics_.size(), false);
    logged_first_sample_.resize(imu_topics_.size(), false);

    // Initialize 12D EKF state: [omega_b(3), f_b(3), d_bg(3), d_ba(3)]
    x_.setZero();
    x_[5] = kGravity;
    P_.setZero();
    P_.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() * 1.0;
    P_.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity() * 10.0;
    P_.block<3, 3>(6, 6) = Eigen::Matrix3d::Identity() * 1e-2;
    P_.block<3, 3>(9, 9) = Eigen::Matrix3d::Identity() * 0.25;

    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(tf_buffer_);

    // Publish RELIABLE so both best-effort (DLIO) and RELIABLE subscribers
    // (ros2 CLI / Zenoh) connect cleanly.
    const auto pub_qos =
        rclcpp::QoS(rclcpp::KeepLast(20)).reliable().durability_volatile();
    imu_pub_ =
        this->create_publisher<sensor_msgs::msg::Imu>(output_topic_, pub_qos);

    imu_cb_group_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);
    pub_cb_group_ = this->create_callback_group(
        rclcpp::CallbackGroupType::MutuallyExclusive);

    auto sub_opt = rclcpp::SubscriptionOptions();
    sub_opt.callback_group = imu_cb_group_;
    // ZED X (GMSL2) delivers IMU samples in per-frame batches; KeepLast(50)
    // prevents queue overflow (SensorDataQoS defaults to KeepLast(5)).
    const auto sub_qos =
        rclcpp::QoS(rclcpp::KeepLast(50)).best_effort().durability_volatile();
    for (std::size_t idx = 0; idx < imu_topics_.size(); ++idx) {
      auto sub = this->create_subscription<sensor_msgs::msg::Imu>(
          imu_topics_[idx], sub_qos,
          [this, idx](const sensor_msgs::msg::Imu::SharedPtr msg) {
            this->handleImu(idx, msg);
          },
          sub_opt);
      imu_subs_.push_back(sub);
    }

    const auto period_ns = std::chrono::nanoseconds(
        static_cast<std::int64_t>(std::llround(1e9 / publish_rate_)));
    pub_timer_ = this->create_wall_timer(
        period_ns, std::bind(&DualImuEkfNode::publishTimerCallback, this),
        pub_cb_group_);

    RCLCPP_INFO(
        this->get_logger(),
        "Dual-IMU EKF started: %zu inputs -> %s (frame: %s, fixed %.1f Hz)",
        imu_topics_.size(), output_topic_.c_str(), target_frame_.c_str(),
        publish_rate_);
  }

private:
  bool resolveExtrinsic(std::size_t idx, const std::string &source_frame) {
    auto &ext = extrinsics_[idx];
    if (ext.valid && ext.frame_id == source_frame) {
      return true;
    }

    if (source_frame.empty() || source_frame == target_frame_) {
      ext.valid = true;
      ext.frame_id = source_frame;
      ext.R = Eigen::Matrix3d::Identity();
      ext.t = Eigen::Vector3d::Zero();
      return true;
    }

    try {
      const auto tf = tf_buffer_.lookupTransform(target_frame_, source_frame,
                                                 tf2::TimePointZero);
      Eigen::Quaterniond q(tf.transform.rotation.w, tf.transform.rotation.x,
                           tf.transform.rotation.y, tf.transform.rotation.z);
      q.normalize();
      ext.R = q.toRotationMatrix();
      ext.t = Eigen::Vector3d(tf.transform.translation.x,
                              tf.transform.translation.y,
                              tf.transform.translation.z);
      ext.frame_id = source_frame;
      ext.valid = true;
      RCLCPP_INFO(this->get_logger(),
                  "Cached IMU[%zu] TF %s -> %s: t=[%.4f, %.4f, %.4f]", idx,
                  source_frame.c_str(), target_frame_.c_str(), ext.t.x(),
                  ext.t.y(), ext.t.z());
      return true;
    } catch (const tf2::TransformException &ex) {
      RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 3000,
          "Waiting for TF %s -> %s for IMU[%zu]: %s", source_frame.c_str(),
          target_frame_.c_str(), idx, ex.what());
      return false;
    }
  }

  void handleImu(std::size_t idx, const sensor_msgs::msg::Imu::SharedPtr &msg) {
    if (!std::isfinite(msg->angular_velocity.x) ||
        !std::isfinite(msg->angular_velocity.y) ||
        !std::isfinite(msg->angular_velocity.z) ||
        !std::isfinite(msg->linear_acceleration.x) ||
        !std::isfinite(msg->linear_acceleration.y) ||
        !std::isfinite(msg->linear_acceleration.z)) {
      return;
    }

    std::lock_guard<std::mutex> lock(ekf_mutex_);

    if (!resolveExtrinsic(idx, msg->header.frame_id)) {
      return;
    }

    const rclcpp::Time rx_now = this->get_clock()->now();
    rclcpp::Time stamp(msg->header.stamp);
    if (stamp.nanoseconds() <= 0) {
      stamp = rx_now;
    }

    // Track gentle offset between ZED IMU header clock and local ROS clock so
    // the fixed-rate 200 Hz timer stamps match ZED point clouds accurately.
    const double sample_offset_sec = (stamp - rx_now).seconds();
    if (!clock_offset_initialized_) {
      clock_offset_sec_ = sample_offset_sec;
      clock_offset_initialized_ = true;
    } else {
      clock_offset_sec_ =
          0.99 * clock_offset_sec_ + 0.01 * sample_offset_sec;
    }

    last_rx_time_[idx] = rx_now;
    rx_seen_[idx] = true;

    const auto &ext = extrinsics_[idx];

    // Rotate raw angular velocity and specific force into target_frame.
    const Eigen::Vector3d omega_raw(msg->angular_velocity.x,
                                    msg->angular_velocity.y,
                                    msg->angular_velocity.z);
    const Eigen::Vector3d accel_raw(msg->linear_acceleration.x,
                                    msg->linear_acceleration.y,
                                    msg->linear_acceleration.z);

    const Eigen::Vector3d omega_b = ext.R * omega_raw;
    Eigen::Vector3d accel_b = ext.R * accel_raw;

    // Physical sanity guard against corrupted sensor packets.
    if (omega_b.norm() > max_valid_gyro_ || accel_b.norm() > max_valid_accel_) {
      RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 2000,
          "Dropped physically invalid IMU[%zu] sample (|w|=%.2f, |a|=%.2f)",
          idx, omega_b.norm(), accel_b.norm());
      return;
    }

    if (!logged_first_sample_[idx]) {
      logged_first_sample_[idx] = true;
      RCLCPP_INFO(
          this->get_logger(),
          "IMU[%zu] first sample in %s: w=[%.4f, %.4f, %.4f] rad/s, "
          "a=[%.3f, %.3f, %.3f] m/s^2",
          idx, target_frame_.c_str(), omega_b.x(), omega_b.y(), omega_b.z(),
          accel_b.x(), accel_b.y(), accel_b.z());
    }

    // Lever-arm compensation: f_b = R*f_i - alpha x r - omega x (omega x r)
    if (enable_lever_arm_ && initialized_ && ext.t.squaredNorm() > 1e-10) {
      const Eigen::Vector3d omega_est = x_.segment<3>(0);
      const Eigen::Vector3d tangential = ang_accel_est_.cross(ext.t);
      const Eigen::Vector3d centripetal =
          omega_est.cross(omega_est.cross(ext.t));
      accel_b -= (tangential + centripetal);
    }

    // Rotate measurement covariances into target_frame.
    const Eigen::Matrix3d R_gyro_sensor = extractOrFallbackCovariance(
        msg->angular_velocity_covariance, default_gyro_var_, min_gyro_var_);
    const Eigen::Matrix3d R_accel_sensor = extractOrFallbackCovariance(
        msg->linear_acceleration_covariance, default_accel_var_,
        min_accel_var_);

    Eigen::Matrix<double, 6, 6> R_meas = Eigen::Matrix<double, 6, 6>::Zero();
    R_meas.block<3, 3>(0, 0) = ext.R * R_gyro_sensor * ext.R.transpose();
    R_meas.block<3, 3>(3, 3) = ext.R * R_accel_sensor * ext.R.transpose();

    Eigen::Matrix<double, 6, 1> z;
    z.segment<3>(0) = omega_b;
    z.segment<3>(3) = accel_b;

    if (!initialized_) {
      x_.segment<3>(0) = omega_b;
      x_.segment<3>(3) = accel_b;
      prev_omega_est_ = omega_b;
      ang_accel_est_.setZero();
      last_filter_stamp_ = stamp;
      // Align initial roll/pitch to measured gravity direction.
      const double acc_norm = accel_b.norm();
      if (acc_norm > 1.0) {
        q_wb_ = Eigen::Quaterniond::FromTwoVectors(accel_b.normalized(),
                                                   Eigen::Vector3d::UnitZ());
        q_wb_.normalize();
      }
      initialized_ = true;
      num_updates_ = 1;
      return;
    }

    // Compute elapsed dt; tolerate small out-of-order jitter between two IMUs.
    double dt = (stamp - last_filter_stamp_).seconds();
    if (dt < -0.05) {
      // Ignore heavily stale out-of-order sample.
      return;
    }
    if (dt < 0.0) {
      dt = 0.0;
    } else if (dt > 0.25) {
      dt = 0.25;
    }

    // Count currently active IMUs for failover behavior.
    int active_imus = 0;
    for (std::size_t i = 0; i < imu_topics_.size(); ++i) {
      if (rx_seen_[i] &&
          (rx_now - last_rx_time_[i]).seconds() <= imu_timeout_sec_) {
        ++active_imus;
      }
    }

    // ---- EKF Predict ----
    // Use a small effective dt floor so interleaved async IMUs arriving with
    // dt ~= 0 still account for inter-camera timing/vibration uncertainty.
    const double predict_dt = std::max(dt, min_predict_dt_);
    if (predict_dt > 0.0) {
      Eigen::Matrix<double, 12, 12> Q = Eigen::Matrix<double, 12, 12>::Zero();
      Q.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity() * (q_gyro_ * predict_dt);
      Q.block<3, 3>(3, 3) =
          Eigen::Matrix3d::Identity() * (q_accel_ * predict_dt);
      if (active_imus >= 2 && dt > 0.0) {
        Q.block<3, 3>(6, 6) =
            Eigen::Matrix3d::Identity() * (q_rel_gyro_bias_ * dt);
        Q.block<3, 3>(9, 9) =
            Eigen::Matrix3d::Identity() * (q_rel_accel_bias_ * dt);
      }
      P_ += Q;
    }

    // ---- EKF Measurement Update ----
    // Symmetric relative bias splitting for 2 IMUs:
    //   IMU 0 observes x - 0.5*db, IMU 1 observes x + 0.5*db.
    // For single IMU or >2 IMUs, additional IMUs observe with s = 0.
    double bias_sign = 0.0;
    if (imu_topics_.size() == 2) {
      bias_sign = (idx == 0) ? -0.5 : 0.5;
    }

    Eigen::Matrix<double, 6, 12> H = Eigen::Matrix<double, 6, 12>::Zero();
    H.block<3, 3>(0, 0) = Eigen::Matrix3d::Identity();
    H.block<3, 3>(3, 3) = Eigen::Matrix3d::Identity();
    if (active_imus >= 2 && bias_sign != 0.0) {
      H.block<3, 3>(0, 6) = Eigen::Matrix3d::Identity() * bias_sign;
      H.block<3, 3>(3, 9) = Eigen::Matrix3d::Identity() * bias_sign;
    }

    const Eigen::Matrix<double, 6, 1> innov = z - H * x_;
    Eigen::Matrix<double, 6, 6> S = H * P_ * H.transpose() + R_meas;
    S = 0.5 * (S + S.transpose());

    Eigen::LDLT<Eigen::Matrix<double, 6, 6>> ldlt(S);
    if (ldlt.info() != Eigen::Success) {
      return;
    }

    const double d2 = innov.dot(ldlt.solve(innov));
    if (dual_imu_updates_ >= warmup_updates_ && active_imus >= 2 &&
        std::isfinite(d2) && d2 > huber_chi2_) {
      // Smooth Huber covariance inflation down-weights single-IMU vibration
      // spikes without hard-rejecting real vehicle impacts/maneuvers.
      const double scale =
          std::min(max_huber_scale_, std::sqrt(d2 / huber_chi2_));
      R_meas *= scale;
      S = H * P_ * H.transpose() + R_meas;
      S = 0.5 * (S + S.transpose());
      ldlt.compute(S);
      if (ldlt.info() != Eigen::Success) {
        return;
      }
      if (d2 > huber_chi2_ * 4.0) {
        RCLCPP_DEBUG_THROTTLE(
            this->get_logger(), *this->get_clock(), 2000,
            "Huber down-weighted IMU[%zu] sample (d^2=%.1f, R*%.1f)", idx, d2,
            scale);
      }
    }

    // Kalman gain K = P H^T S^-1  (solved without explicit matrix inverse)
    const Eigen::Matrix<double, 12, 6> PHt = P_ * H.transpose();
    const Eigen::Matrix<double, 12, 6> K = ldlt.solve(PHt.transpose()).transpose();

    x_ += K * innov;

    // Clamp relative biases to physically reasonable bounds.
    for (int i = 0; i < 3; ++i) {
      x_[6 + i] = std::clamp(x_[6 + i], -max_rel_gyro_bias_, max_rel_gyro_bias_);
      x_[9 + i] =
          std::clamp(x_[9 + i], -max_rel_accel_bias_, max_rel_accel_bias_);
    }

    // Joseph-form covariance update for numerical stability.
    const Eigen::Matrix<double, 12, 12> I_KH =
        Eigen::Matrix<double, 12, 12>::Identity() - K * H;
    P_ = I_KH * P_ * I_KH.transpose() + K * R_meas * K.transpose();
    P_ = 0.5 * (P_ + P_.transpose());

    // Update low-pass filtered angular acceleration & attitude quaternion.
    const Eigen::Vector3d omega_now = x_.segment<3>(0);
    const Eigen::Vector3d accel_now = x_.segment<3>(3);
    if (dt > 1e-4) {
      const Eigen::Vector3d raw_ang_accel = (omega_now - prev_omega_est_) / dt;
      ang_accel_est_ = ang_accel_lpf_alpha_ * raw_ang_accel +
                       (1.0 - ang_accel_lpf_alpha_) * ang_accel_est_;
      prev_omega_est_ = omega_now;

      // Propagate attitude quaternion with fused body angular velocity.
      const Eigen::Quaterniond omega_q(0.0, omega_now.x(), omega_now.y(),
                                       omega_now.z());
      const Eigen::Quaterniond dq = q_wb_ * omega_q;
      q_wb_.w() += 0.5 * dt * dq.w();
      q_wb_.x() += 0.5 * dt * dq.x();
      q_wb_.y() += 0.5 * dt * dq.y();
      q_wb_.z() += 0.5 * dt * dq.z();
      q_wb_.normalize();

      // Gentle gravity tilt correction when total accel is near 1g.
      const double acc_mag = accel_now.norm();
      if (attitude_gravity_gain_ > 0.0 && std::abs(acc_mag - kGravity) < 1.5) {
        const Eigen::Vector3d g_meas_world =
            (q_wb_ * accel_now).normalized();
        const Eigen::Quaterniond q_tilt = Eigen::Quaterniond::FromTwoVectors(
            g_meas_world, Eigen::Vector3d::UnitZ());
        const Eigen::Quaterniond q_corr =
            Eigen::Quaterniond::Identity().slerp(attitude_gravity_gain_, q_tilt);
        q_wb_ = (q_corr * q_wb_).normalized();
      }
    }

    if (stamp > last_filter_stamp_) {
      last_filter_stamp_ = stamp;
    }
    ++num_updates_;
    if (active_imus >= 2) {
      ++dual_imu_updates_;
    }
  }

  void publishTimerCallback() {
    const rclcpp::Time now = this->get_clock()->now();

    Eigen::Matrix<double, 12, 1> x_snap;
    Eigen::Matrix<double, 12, 12> P_snap;
    Eigen::Quaterniond q_snap;
    double offset_sec = 0.0;

    {
      std::lock_guard<std::mutex> lock(ekf_mutex_);
      if (!initialized_) {
        return;
      }

      bool any_fresh = false;
      for (std::size_t i = 0; i < imu_topics_.size(); ++i) {
        if (rx_seen_[i] &&
            (now - last_rx_time_[i]).seconds() <= imu_timeout_sec_) {
          any_fresh = true;
          break;
        }
      }
      if (!any_fresh) {
        return;
      }

      x_snap = x_;
      P_snap = P_;
      q_snap = q_wb_;
      offset_sec = clock_offset_initialized_ ? clock_offset_sec_ : 0.0;
    }

    const std::int64_t offset_ns =
        static_cast<std::int64_t>(std::llround(offset_sec * 1e9));
    rclcpp::Time pub_stamp(now.nanoseconds() + offset_ns, RCL_ROS_TIME);
    if (has_published_ && pub_stamp <= last_pub_stamp_) {
      pub_stamp =
          last_pub_stamp_ + rclcpp::Duration(0, 1000);  // +1 us monotonic
    }

    sensor_msgs::msg::Imu out;
    out.header.stamp = pub_stamp;
    out.header.frame_id = target_frame_;

    out.orientation.w = q_snap.w();
    out.orientation.x = q_snap.x();
    out.orientation.y = q_snap.y();
    out.orientation.z = q_snap.z();
    out.orientation_covariance = {1e-2, 0.0, 0.0,
                                  0.0, 1e-2, 0.0,
                                  0.0, 0.0, 1e-1};

    out.angular_velocity.x = x_snap[0];
    out.angular_velocity.y = x_snap[1];
    out.angular_velocity.z = x_snap[2];

    out.linear_acceleration.x = x_snap[3];
    out.linear_acceleration.y = x_snap[4];
    out.linear_acceleration.z = x_snap[5];

    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) {
        const std::size_t k = static_cast<std::size_t>(r * 3 + c);
        out.angular_velocity_covariance[k] = P_snap(r, c);
        out.linear_acceleration_covariance[k] = P_snap(3 + r, 3 + c);
      }
    }

    imu_pub_->publish(out);
    last_pub_stamp_ = pub_stamp;
    has_published_ = true;
  }

  // Parameters
  std::vector<std::string> imu_topics_;
  std::string output_topic_;
  std::string target_frame_;
  double publish_rate_ = 150.0;
  double imu_timeout_sec_ = 0.25;

  double q_gyro_ = 15.0;
  double q_accel_ = 120.0;
  double q_rel_gyro_bias_ = 1e-6;
  double q_rel_accel_bias_ = 1e-5;
  double default_gyro_var_ = 4.0e-4;
  double default_accel_var_ = 2.5e-2;
  double min_gyro_var_ = 1.0e-4;
  double min_accel_var_ = 1.0e-2;
  double min_predict_dt_ = 0.002;

  bool enable_lever_arm_ = true;
  double ang_accel_lpf_alpha_ = 0.15;
  double huber_chi2_ = 25.0;
  double max_huber_scale_ = 25.0;
  double max_valid_gyro_ = 35.0;
  double max_valid_accel_ = 80.0;
  int warmup_updates_ = 100;
  double max_rel_gyro_bias_ = 0.2;
  double max_rel_accel_bias_ = 1.5;
  double attitude_gravity_gain_ = 0.02;

  // ROS interfaces
  tf2_ros::Buffer tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::CallbackGroup::SharedPtr imu_cb_group_;
  rclcpp::CallbackGroup::SharedPtr pub_cb_group_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr> imu_subs_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::TimerBase::SharedPtr pub_timer_;

  // Filter state
  std::mutex ekf_mutex_;
  std::vector<CachedExtrinsic> extrinsics_;
  std::vector<rclcpp::Time> last_rx_time_;
  std::vector<bool> rx_seen_;
  std::vector<bool> logged_first_sample_;

  bool initialized_ = false;
  bool has_published_ = false;
  bool clock_offset_initialized_ = false;
  double clock_offset_sec_ = 0.0;
  int num_updates_ = 0;
  int dual_imu_updates_ = 0;
  rclcpp::Time last_filter_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_pub_stamp_{0, 0, RCL_ROS_TIME};

  Eigen::Matrix<double, 12, 1> x_;
  Eigen::Matrix<double, 12, 12> P_;
  Eigen::Vector3d prev_omega_est_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d ang_accel_est_ = Eigen::Vector3d::Zero();
  Eigen::Quaterniond q_wb_ = Eigen::Quaterniond::Identity();
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<DualImuEkfNode>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),
                                                      2);
    executor.add_node(node);
    executor.spin();
  } catch (const std::exception &ex) {
    RCLCPP_FATAL(rclcpp::get_logger("dual_imu_ekf"), "Fatal error: %s",
                 ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
