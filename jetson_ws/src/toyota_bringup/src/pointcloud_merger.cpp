#include <Eigen/Core>
#include <Eigen/Geometry>

#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace {

struct SourceSlot {
  pcl::PointCloud<pcl::PointXYZ>::ConstPtr cloud;
  rclcpp::Time msg_stamp{0, 0, RCL_ROS_TIME};
  rclcpp::Time rx_time{0, 0, RCL_ROS_TIME};
  std::uint64_t seq = 0;
  bool valid = false;
};

bool findXyzOffsets(const sensor_msgs::msg::PointCloud2 &msg,
                    std::size_t &x_off, std::size_t &y_off,
                    std::size_t &z_off) {
  bool has_x = false;
  bool has_y = false;
  bool has_z = false;
  for (const auto &field : msg.fields) {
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
  return has_x && has_y && has_z;
}

}  // namespace

class PointCloudMergerNode : public rclcpp::Node {
public:
  PointCloudMergerNode()
      : Node("pointcloud_merger"), tf_buffer_(this->get_clock()) {
    this->declare_parameter<std::vector<std::string>>(
        "input_topics",
        {"/zed_01/zed_node/point_cloud/cloud_registered",
         "/zed_02/zed_node/point_cloud/cloud_registered"});
    this->declare_parameter<std::string>("output_topic", "/merged/lidar_cloud");
    this->declare_parameter<std::string>("target_frame", "base_link");
    this->declare_parameter<double>("publish_rate", 30.0);
    this->declare_parameter<double>("max_age_sec", 0.25);
    this->declare_parameter<int>("min_sources", 1);

    // LiDAR-like range & density preprocessing
    this->declare_parameter<double>("min_range", 0.4);
    this->declare_parameter<double>("max_range", 10.0);
    this->declare_parameter<double>("min_z", -2.0);
    this->declare_parameter<double>("max_z", 3.0);
    this->declare_parameter<bool>("enable_z_filter", false);
    this->declare_parameter<double>("per_source_voxel_size", 0.15);
    this->declare_parameter<double>("voxel_size", 0.15);
    this->declare_parameter<int>("max_points", 12000);
    this->declare_parameter<bool>("use_best_effort_sub", false);

    input_topics_ = this->get_parameter("input_topics").as_string_array();
    output_topic_ = this->get_parameter("output_topic").as_string();
    target_frame_ = this->get_parameter("target_frame").as_string();
    publish_rate_ = this->get_parameter("publish_rate").as_double();
    max_age_sec_ = this->get_parameter("max_age_sec").as_double();
    min_sources_ = std::max<int>(1, this->get_parameter("min_sources").as_int());

    min_range_ = std::max(0.0, this->get_parameter("min_range").as_double());
    max_range_ = this->get_parameter("max_range").as_double();
    min_z_ = this->get_parameter("min_z").as_double();
    max_z_ = this->get_parameter("max_z").as_double();
    enable_z_filter_ = this->get_parameter("enable_z_filter").as_bool();
    per_source_voxel_size_ =
        this->get_parameter("per_source_voxel_size").as_double();
    voxel_size_ = this->get_parameter("voxel_size").as_double();
    max_points_ = this->get_parameter("max_points").as_int();
    use_best_effort_sub_ = this->get_parameter("use_best_effort_sub").as_bool();

    if (input_topics_.empty()) {
      throw rclcpp::exceptions::InvalidParameterValueException(
          "input_topics must contain at least one point cloud topic");
    }
    if (publish_rate_ <= 0.0) {
      throw rclcpp::exceptions::InvalidParameterValueException(
          "publish_rate must be > 0");
    }

    slots_.resize(input_topics_.size());
    last_published_seqs_.assign(input_topics_.size(), 0);

    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(tf_buffer_);

    const auto pub_qos =
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();
    pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(output_topic_,
                                                                 pub_qos);

    auto sub_qos = rclcpp::QoS(rclcpp::KeepLast(1)).durability_volatile();
    if (use_best_effort_sub_) {
      sub_qos.best_effort();
    } else {
      sub_qos.reliable();
    }

    for (std::size_t idx = 0; idx < input_topics_.size(); ++idx) {
      auto sub = this->create_subscription<sensor_msgs::msg::PointCloud2>(
          input_topics_[idx], sub_qos,
          [this, idx](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
            this->handleCloud(idx, msg);
          });
      subs_.push_back(sub);
    }

    const auto period = std::chrono::duration<double>(1.0 / publish_rate_);
    timer_ = this->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        std::bind(&PointCloudMergerNode::publishMerged, this));

    RCLCPP_INFO(this->get_logger(),
                "PointCloud merger started: %zu inputs -> %s (frame=%s, "
                "rate=%.1f Hz, voxel=%.2fm, range=[%.2f, %.2f]m)",
                input_topics_.size(), output_topic_.c_str(),
                target_frame_.c_str(), publish_rate_, voxel_size_, min_range_,
                max_range_);
  }

private:
  bool getCachedTransform(const std::string &source_frame,
                          Eigen::Matrix4f &T_out) {
    if (source_frame.empty() || source_frame == target_frame_) {
      T_out = Eigen::Matrix4f::Identity();
      return true;
    }

    {
      std::lock_guard<std::mutex> lock(tf_cache_mutex_);
      const auto it = tf_cache_.find(source_frame);
      if (it != tf_cache_.end()) {
        T_out = it->second;
        return true;
      }
    }

    try {
      const auto tf = tf_buffer_.lookupTransform(target_frame_, source_frame,
                                                 tf2::TimePointZero);
      Eigen::Quaternionf q(
          static_cast<float>(tf.transform.rotation.w),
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
        std::lock_guard<std::mutex> lock(tf_cache_mutex_);
        tf_cache_[source_frame] = T;
      }
      RCLCPP_INFO(this->get_logger(),
                  "Cached static TF %s -> %s: t=[%.4f, %.4f, %.4f]",
                  source_frame.c_str(), target_frame_.c_str(), T(0, 3), T(1, 3),
                  T(2, 3));
      T_out = T;
      return true;
    } catch (const tf2::TransformException &ex) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                           "Waiting for TF %s -> %s: %s", source_frame.c_str(),
                           target_frame_.c_str(), ex.what());
      return false;
    }
  }

  void handleCloud(std::size_t idx,
                   const sensor_msgs::msg::PointCloud2::SharedPtr &msg) {
    if (msg->data.empty() || msg->point_step == 0) {
      return;
    }

    std::size_t x_off = 0;
    std::size_t y_off = 0;
    std::size_t z_off = 0;
    if (!findXyzOffsets(*msg, x_off, y_off, z_off)) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                           "Cloud on topic '%s' missing FLOAT32 x/y/z fields",
                           input_topics_[idx].c_str());
      return;
    }

    Eigen::Matrix4f T = Eigen::Matrix4f::Identity();
    if (!getCachedTransform(msg->header.frame_id, T)) {
      return;
    }

    const std::size_t num_points =
        static_cast<std::size_t>(msg->width) *
        static_cast<std::size_t>(msg->height);
    const std::size_t max_off = std::max({x_off, y_off, z_off}) + sizeof(float);
    if (msg->point_step < max_off) {
      return;
    }

    auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    cloud->points.reserve(std::min<std::size_t>(num_points, 32768));

    const float min_r2 = static_cast<float>(min_range_ * min_range_);
    const float max_r2 =
        (max_range_ > 0.0) ? static_cast<float>(max_range_ * max_range_) : -1.0f;
    const float min_z = static_cast<float>(min_z_);
    const float max_z = static_cast<float>(max_z_);

    const uint8_t *base_ptr = msg->data.data();
    const std::size_t data_size = msg->data.size();
    const std::size_t step = msg->point_step;

    for (std::size_t i = 0; i < num_points; ++i) {
      const std::size_t offset = i * step;
      if (offset + max_off > data_size) {
        break;
      }

      float x = 0.0f;
      float y = 0.0f;
      float z = 0.0f;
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

      const float tx = T(0, 0) * x + T(0, 1) * y + T(0, 2) * z + T(0, 3);
      const float ty = T(1, 0) * x + T(1, 1) * y + T(1, 2) * z + T(1, 3);
      const float tz = T(2, 0) * x + T(2, 1) * y + T(2, 2) * z + T(2, 3);

      if (enable_z_filter_ && (tz < min_z || tz > max_z)) {
        continue;
      }

      cloud->points.emplace_back(tx, ty, tz);
    }

    if (cloud->points.empty()) {
      return;
    }

    cloud->width = static_cast<std::uint32_t>(cloud->points.size());
    cloud->height = 1;
    cloud->is_dense = true;

    if (per_source_voxel_size_ > 0.0) {
      auto filtered = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
      pcl::VoxelGrid<pcl::PointXYZ> vg;
      const float leaf = static_cast<float>(per_source_voxel_size_);
      vg.setLeafSize(leaf, leaf, leaf);
      vg.setInputCloud(cloud);
      vg.filter(*filtered);
      cloud = filtered;
    }

    const rclcpp::Time rx_now = this->get_clock()->now();
    rclcpp::Time stamp(msg->header.stamp);
    if (stamp.nanoseconds() <= 0) {
      stamp = rx_now;
    }

    std::lock_guard<std::mutex> lock(slots_mutex_);
    auto &slot = slots_[idx];
    slot.cloud = cloud;
    slot.msg_stamp = stamp;
    slot.rx_time = rx_now;
    slot.seq += 1;
    slot.valid = true;
  }

  void publishMerged() {
    const rclcpp::Time now = this->get_clock()->now();
    std::vector<pcl::PointCloud<pcl::PointXYZ>::ConstPtr> active_clouds;
    active_clouds.reserve(slots_.size());
    rclcpp::Time latest_stamp(0, 0, RCL_ROS_TIME);
    bool has_new_data = false;
    std::vector<std::uint64_t> snapshot_seqs(slots_.size(), 0);

    {
      std::lock_guard<std::mutex> lock(slots_mutex_);
      for (std::size_t i = 0; i < slots_.size(); ++i) {
        const auto &slot = slots_[i];
        snapshot_seqs[i] = slot.seq;
        if (!slot.valid || !slot.cloud || slot.cloud->empty()) {
          continue;
        }
        const double age = (now - slot.rx_time).seconds();
        if (age > max_age_sec_) {
          continue;
        }
        if (slot.seq != last_published_seqs_[i]) {
          has_new_data = true;
        }
        active_clouds.push_back(slot.cloud);
        if (slot.msg_stamp > latest_stamp) {
          latest_stamp = slot.msg_stamp;
        }
      }
    }

    if (!has_new_data || static_cast<int>(active_clouds.size()) < min_sources_) {
      return;
    }

    last_published_seqs_ = snapshot_seqs;

    auto merged = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    std::size_t total_pts = 0;
    for (const auto &c : active_clouds) {
      total_pts += c->points.size();
    }
    merged->points.reserve(total_pts);
    for (const auto &c : active_clouds) {
      merged->points.insert(merged->points.end(), c->points.begin(),
                            c->points.end());
    }
    merged->width = static_cast<std::uint32_t>(merged->points.size());
    merged->height = 1;
    merged->is_dense = true;

    if (voxel_size_ > 0.0 &&
        (active_clouds.size() > 1 || per_source_voxel_size_ <= 0.0 ||
         std::abs(voxel_size_ - per_source_voxel_size_) > 1e-4)) {
      auto voxelized = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
      pcl::VoxelGrid<pcl::PointXYZ> vg;
      const float leaf = static_cast<float>(voxel_size_);
      vg.setLeafSize(leaf, leaf, leaf);
      vg.setInputCloud(merged);
      vg.filter(*voxelized);
      merged = voxelized;
    }

    if (max_points_ > 0 &&
        static_cast<int>(merged->points.size()) > max_points_) {
      auto capped = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
      const std::size_t out_n = static_cast<std::size_t>(max_points_);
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

    sensor_msgs::msg::PointCloud2 out_msg;
    pcl::toROSMsg(*merged, out_msg);
    out_msg.header.stamp =
        (latest_stamp.nanoseconds() > 0) ? latest_stamp : now;
    out_msg.header.frame_id = target_frame_;
    out_msg.is_dense = true;
    pub_->publish(out_msg);
  }

  // Parameters
  std::vector<std::string> input_topics_;
  std::string output_topic_;
  std::string target_frame_;
  double publish_rate_ = 30.0;
  double max_age_sec_ = 0.25;
  int min_sources_ = 1;

  double min_range_ = 0.4;
  double max_range_ = 10.0;
  double min_z_ = -2.0;
  double max_z_ = 3.0;
  bool enable_z_filter_ = false;
  double per_source_voxel_size_ = 0.15;
  double voxel_size_ = 0.15;
  int max_points_ = 12000;
  bool use_best_effort_sub_ = false;

  // ROS interfaces
  tf2_ros::Buffer tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr>
      subs_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  // Caches
  std::mutex tf_cache_mutex_;
  std::unordered_map<std::string, Eigen::Matrix4f> tf_cache_;

  std::mutex slots_mutex_;
  std::vector<SourceSlot> slots_;
  std::vector<std::uint64_t> last_published_seqs_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<PointCloudMergerNode>();
    rclcpp::spin(node);
  } catch (const std::exception &ex) {
    RCLCPP_FATAL(rclcpp::get_logger("pointcloud_merger"), "Fatal error: %s",
                 ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
