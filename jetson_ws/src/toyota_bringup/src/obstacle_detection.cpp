#include "pcl/PCLPointCloud2.h"
#include "pcl/filters/crop_box.h"
#include "pcl/filters/voxel_grid.h"
#include "pcl_conversions/pcl_conversions.h"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/header.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <exception>
#include <functional>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

class ObstacleDetection : public rclcpp::Node {
public:
  ObstacleDetection()
      : Node("obstacle_detection"), tf_buffer_(this->get_clock()) {
    // Parameters
    this->declare_parameter("input_topic",
                            "/zed/zed_node/point_cloud/cloud_registered");
    this->declare_parameter("crop_frame", "zed_left_camera_frame");
    this->declare_parameter("min_x", 0.0);
    this->declare_parameter("max_x", 5.0);
    this->declare_parameter("min_y", -1.0);
    this->declare_parameter("max_y", 1.0);
    this->declare_parameter("min_z", -2.5);
    this->declare_parameter("max_z", 1.5);
    this->declare_parameter("cropbox_pitch", 0.0);
    this->declare_parameter("display_voxel_size", 1.5);
    this->declare_parameter("max_display_points", 20000);
    this->declare_parameter("processing_rate", 10.0);

    input_topic_ = this->get_parameter("input_topic").as_string();
    crop_frame_ = this->get_parameter("crop_frame").as_string();
    min_x_ = this->get_parameter("min_x").as_double();
    max_x_ = this->get_parameter("max_x").as_double();
    min_y_ = this->get_parameter("min_y").as_double();
    max_y_ = this->get_parameter("max_y").as_double();
    min_z_ = this->get_parameter("min_z").as_double();
    max_z_ = this->get_parameter("max_z").as_double();
    cropbox_pitch_ = this->get_parameter("cropbox_pitch").as_double();
    display_voxel_size_ = this->get_parameter("display_voxel_size").as_double();
    max_display_points_ = this->get_parameter("max_display_points").as_int();
    processing_rate_ = this->get_parameter("processing_rate").as_double();

    if (!validate_configuration(min_x_, max_x_, min_y_, max_y_, min_z_, max_z_,
                                cropbox_pitch_, display_voxel_size_,
                                max_display_points_, processing_rate_)) {
      throw rclcpp::exceptions::InvalidParameterValueException(
          "Invalid obstacle detection configuration");
    }

    // Publishers
    const auto output_qos =
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();

    pub_normal_cloud_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/obstacle_detection/normal_cloud", output_qos);
    pub_obstacle_cloud_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/obstacle_detection/obstacle_cloud", output_qos);

    // Subscribers
    const auto input_qos =
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();
    const auto config_qos =
        rclcpp::QoS(rclcpp::KeepLast(1)).best_effort().durability_volatile();

    sub_pointcloud_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topic_, input_qos,
        std::bind(&ObstacleDetection::callback_pointcloud, this,
                  std::placeholders::_1));

    sub_cropbox_config_ =
        this->create_subscription<std_msgs::msg::Float64MultiArray>(
            "/obstacle_detection/cropbox_config", config_qos,
            std::bind(&ObstacleDetection::callback_cropbox_config, this,
                      std::placeholders::_1));

    sub_crop_frame_ = this->create_subscription<std_msgs::msg::String>(
        "/obstacle_detection/crop_frame", config_qos,
        std::bind(&ObstacleDetection::callback_crop_frame, this,
                  std::placeholders::_1));

    // Services
    srv_get_cropbox_state_ = this->create_service<std_srvs::srv::Trigger>(
        "/obstacle_detection/get_cropbox_state",
        std::bind(&ObstacleDetection::callback_get_cropbox_state, this,
                  std::placeholders::_1, std::placeholders::_2));

    // TF
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(tf_buffer_);

    // Dynamic parameter validation
    parameter_callback_handle_ = this->add_on_set_parameters_callback(std::bind(
        &ObstacleDetection::callback_parameters, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "Obstacle detection started.");
    RCLCPP_INFO(this->get_logger(), "Input topic: %s", input_topic_.c_str());
    RCLCPP_INFO(this->get_logger(), "Crop frame: %s", crop_frame_.c_str());
  }

private:
  // Parameters
  std::string input_topic_;
  std::string crop_frame_;
  double min_x_;
  double max_x_;
  double min_y_;
  double max_y_;
  double min_z_;
  double max_z_;
  double cropbox_pitch_;
  double display_voxel_size_;
  int64_t max_display_points_;
  double processing_rate_;
  bool got_process_time_ = false;
  rclcpp::Time last_process_time_;

  // Publishers
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_normal_cloud_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr
      pub_obstacle_cloud_;

  // Subscribers
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr
      sub_pointcloud_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr
      sub_cropbox_config_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_crop_frame_;

  // Services
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr srv_get_cropbox_state_;

  // TF
  tf2_ros::Buffer tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  // Parameter callback
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr
      parameter_callback_handle_;
  std::mutex configuration_mutex_;

  static bool validate_configuration(double min_x, double max_x, double min_y,
                                     double max_y, double min_z, double max_z,
                                     double cropbox_pitch,
                                     double display_voxel_size,
                                     int64_t max_display_points,
                                     double processing_rate) {
    return std::isfinite(min_x) && std::isfinite(max_x) &&
           std::isfinite(min_y) && std::isfinite(max_y) &&
           std::isfinite(min_z) && std::isfinite(max_z) && min_x < max_x &&
           min_y < max_y && min_z < max_z && std::isfinite(cropbox_pitch) &&
           std::isfinite(display_voxel_size) && display_voxel_size > 0.0 &&
           max_display_points > 0 && std::isfinite(processing_rate) &&
           processing_rate >= 0.0;
  }

  rcl_interfaces::msg::SetParametersResult
  callback_parameters(const std::vector<rclcpp::Parameter> &parameters) {
    std::lock_guard<std::mutex> lock(configuration_mutex_);

    std::string crop_frame = crop_frame_;
    double min_x = min_x_;
    double max_x = max_x_;
    double min_y = min_y_;
    double max_y = max_y_;
    double min_z = min_z_;
    double max_z = max_z_;
    double cropbox_pitch = cropbox_pitch_;
    double display_voxel_size = display_voxel_size_;
    int64_t max_display_points = max_display_points_;
    double processing_rate = processing_rate_;

    rcl_interfaces::msg::SetParametersResult result;
    result.successful = false;

    for (const auto &parameter : parameters) {
      if (parameter.get_name() == "input_topic") {
        result.reason = "input_topic cannot be changed at runtime";
        return result;
      }

      if (parameter.get_name() == "crop_frame") {
        crop_frame = parameter.as_string();
      } else if (parameter.get_name() == "min_x") {
        min_x = parameter.as_double();
      } else if (parameter.get_name() == "max_x") {
        max_x = parameter.as_double();
      } else if (parameter.get_name() == "min_y") {
        min_y = parameter.as_double();
      } else if (parameter.get_name() == "max_y") {
        max_y = parameter.as_double();
      } else if (parameter.get_name() == "min_z") {
        min_z = parameter.as_double();
      } else if (parameter.get_name() == "max_z") {
        max_z = parameter.as_double();
      } else if (parameter.get_name() == "cropbox_pitch") {
        cropbox_pitch = parameter.as_double();
      } else if (parameter.get_name() == "display_voxel_size") {
        display_voxel_size = parameter.as_double();
      } else if (parameter.get_name() == "max_display_points") {
        max_display_points = parameter.as_int();
      } else if (parameter.get_name() == "processing_rate") {
        processing_rate = parameter.as_double();
      }
    }

    if (crop_frame.empty()) {
      result.reason = "crop_frame cannot be empty";
      return result;
    }

    if (!validate_configuration(min_x, max_x, min_y, max_y, min_z, max_z,
                                cropbox_pitch, display_voxel_size,
                                max_display_points, processing_rate)) {
      result.reason = "crop limits or display limits are invalid";
      return result;
    }

    crop_frame_ = crop_frame;
    min_x_ = min_x;
    max_x_ = max_x;
    min_y_ = min_y;
    max_y_ = max_y;
    min_z_ = min_z;
    max_z_ = max_z;
    cropbox_pitch_ = cropbox_pitch;
    display_voxel_size_ = display_voxel_size;
    max_display_points_ = max_display_points;
    processing_rate_ = processing_rate;
    got_process_time_ = false;

    result.successful = true;
    result.reason = "configuration accepted";
    RCLCPP_INFO(this->get_logger(), "Obstacle detection parameters updated.");
    return result;
  }

  void callback_cropbox_config(
      const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
    if (msg->data.size() < 9) {
      RCLCPP_WARN(this->get_logger(),
                  "Cropbox config requires at least 9 values: limits, voxel, "
                  "max points, rate.");
      return;
    }

    // Keep the first 9 values backward-compatible; pitch is appended at
    // index 9.
    std::vector<rclcpp::Parameter> parameters = {
        rclcpp::Parameter("min_x", msg->data[0]),
        rclcpp::Parameter("max_x", msg->data[1]),
        rclcpp::Parameter("min_y", msg->data[2]),
        rclcpp::Parameter("max_y", msg->data[3]),
        rclcpp::Parameter("min_z", msg->data[4]),
        rclcpp::Parameter("max_z", msg->data[5]),
        rclcpp::Parameter("display_voxel_size", msg->data[6]),
        rclcpp::Parameter("max_display_points",
                          static_cast<int64_t>(msg->data[7])),
        rclcpp::Parameter("processing_rate", msg->data[8]),
    };

    if (msg->data.size() >= 10) {
      parameters.emplace_back("cropbox_pitch", msg->data[9]);
    }

    const auto results = this->set_parameters(parameters);

    if (!results.empty() && !results.front().successful) {
      RCLCPP_WARN(this->get_logger(), "Cropbox config rejected: %s",
                  results.front().reason.c_str());
    }
  }

  void callback_crop_frame(const std_msgs::msg::String::SharedPtr msg) {
    if (msg->data.empty()) {
      return;
    }

    const auto results = this->set_parameters({
        rclcpp::Parameter("crop_frame", msg->data),
    });

    if (!results.empty() && !results.front().successful) {
      RCLCPP_WARN(this->get_logger(), "Crop frame rejected: %s",
                  results.front().reason.c_str());
    }
  }

  void callback_get_cropbox_state(
      std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
    std::string crop_frame;
    double min_x;
    double max_x;
    double min_y;
    double max_y;
    double min_z;
    double max_z;
    double cropbox_pitch;
    double display_voxel_size;
    int64_t max_display_points;
    double processing_rate;

    {
      std::lock_guard<std::mutex> lock(configuration_mutex_);
      crop_frame = crop_frame_;
      min_x = min_x_;
      max_x = max_x_;
      min_y = min_y_;
      max_y = max_y_;
      min_z = min_z_;
      max_z = max_z_;
      cropbox_pitch = cropbox_pitch_;
      display_voxel_size = display_voxel_size_;
      max_display_points = max_display_points_;
      processing_rate = processing_rate_;
    }

    std::ostringstream state;
    state << std::setprecision(10) << "{\"crop_frame\":\"" << crop_frame
          << "\","
          << "\"min_x\":" << min_x << ","
          << "\"max_x\":" << max_x << ","
          << "\"min_y\":" << min_y << ","
          << "\"max_y\":" << max_y << ","
          << "\"min_z\":" << min_z << ","
          << "\"max_z\":" << max_z << ","
          << "\"cropbox_pitch\":" << cropbox_pitch << ","
          << "\"display_voxel_size\":" << display_voxel_size << ","
          << "\"max_display_points\":" << max_display_points << ","
          << "\"processing_rate\":" << processing_rate << "}";

    response->success = true;
    response->message = state.str();
  }

  void callback_pointcloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    std::string crop_frame;
    double min_x;
    double max_x;
    double min_y;
    double max_y;
    double min_z;
    double max_z;
    double cropbox_pitch;
    double display_voxel_size;
    int64_t max_display_points;
    double processing_rate;

    {
      std::lock_guard<std::mutex> lock(configuration_mutex_);
      crop_frame = crop_frame_;
      min_x = min_x_;
      max_x = max_x_;
      min_y = min_y_;
      max_y = max_y_;
      min_z = min_z_;
      max_z = max_z_;
      cropbox_pitch = cropbox_pitch_;
      display_voxel_size = display_voxel_size_;
      max_display_points = max_display_points_;
      processing_rate = processing_rate_;
    }

    const rclcpp::Time current_time = this->get_clock()->now();
    if (processing_rate > 0.0 && got_process_time_ &&
        (current_time - last_process_time_).seconds() <
            (1.0 / processing_rate)) {
      return;
    }
    last_process_time_ = current_time;
    got_process_time_ = true;

    sensor_msgs::msg::PointCloud2 transformed_cloud;
    const sensor_msgs::msg::PointCloud2 *cloud_msg = msg.get();

    if (msg->header.frame_id != crop_frame) {
      try {
        const auto transform = tf_buffer_.lookupTransform(
            crop_frame, msg->header.frame_id, rclcpp::Time(msg->header.stamp),
            rclcpp::Duration::from_seconds(0.05));
        tf2::doTransform(*msg, transformed_cloud, transform);
        cloud_msg = &transformed_cloud;
      } catch (const tf2::TransformException &exception) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                             "Unable to transform cloud from '%s' to '%s': %s",
                             msg->header.frame_id.c_str(), crop_frame.c_str(),
                             exception.what());
        return;
      }
    }

    pcl::PCLPointCloud2 pcl_cloud;
    pcl_conversions::toPCL(*cloud_msg, pcl_cloud);

    auto input_cloud =
        pcl::PCLPointCloud2::Ptr(new pcl::PCLPointCloud2(pcl_cloud));

    pcl::PCLPointCloud2 voxelized_cloud;
    pcl::VoxelGrid<pcl::PCLPointCloud2> input_voxel_filter;
    input_voxel_filter.setInputCloud(input_cloud);
    input_voxel_filter.setLeafSize(static_cast<float>(display_voxel_size),
                                   static_cast<float>(display_voxel_size),
                                   static_cast<float>(display_voxel_size));
    input_voxel_filter.filter(voxelized_cloud);
    input_cloud.reset(new pcl::PCLPointCloud2(voxelized_cloud));

    const Eigen::Vector4f min_point(static_cast<float>(min_x),
                                    static_cast<float>(min_y),
                                    static_cast<float>(min_z), 1.0F);
    const Eigen::Vector4f max_point(static_cast<float>(max_x),
                                    static_cast<float>(max_y),
                                    static_cast<float>(max_z), 1.0F);

    const float pitch_radians =
        static_cast<float>(cropbox_pitch * 3.14159265358979323846 / 180.0);
    const Eigen::Matrix3f inverse_box_rotation =
        Eigen::AngleAxisf(-pitch_radians, Eigen::Vector3f::UnitY())
            .toRotationMatrix();
    Eigen::Affine3f cropbox_transform = Eigen::Affine3f::Identity();
    cropbox_transform.linear() = inverse_box_rotation;

    pcl::PCLPointCloud2 obstacle_cloud;
    pcl::CropBox<pcl::PCLPointCloud2> obstacle_filter;
    obstacle_filter.setMin(min_point);
    obstacle_filter.setMax(max_point);
    obstacle_filter.setTransform(cropbox_transform);
    obstacle_filter.setNegative(false);
    obstacle_filter.setInputCloud(input_cloud);
    obstacle_filter.filter(obstacle_cloud);

    pcl::PCLPointCloud2 normal_cloud;
    pcl::CropBox<pcl::PCLPointCloud2> normal_filter;
    normal_filter.setMin(min_point);
    normal_filter.setMax(max_point);
    normal_filter.setTransform(cropbox_transform);
    normal_filter.setNegative(true);
    normal_filter.setInputCloud(input_cloud);
    normal_filter.filter(normal_cloud);

    obstacle_cloud = limit_point_count(obstacle_cloud, max_display_points);
    normal_cloud = limit_point_count(normal_cloud, max_display_points);

    publish_cloud(obstacle_cloud, cloud_msg->header, pub_obstacle_cloud_);
    publish_cloud(normal_cloud, cloud_msg->header, pub_normal_cloud_);
  }

  static pcl::PCLPointCloud2
  limit_point_count(const pcl::PCLPointCloud2 &input_cloud,
                    int64_t max_display_points) {
    if (max_display_points <= 0 ||
        static_cast<int64_t>(input_cloud.width) *
                static_cast<int64_t>(input_cloud.height) <=
            max_display_points ||
        input_cloud.point_step == 0) {
      return input_cloud;
    }

    const std::size_t point_count =
        static_cast<std::size_t>(input_cloud.width) *
        static_cast<std::size_t>(input_cloud.height);
    const std::size_t output_count =
        static_cast<std::size_t>(max_display_points);
    const std::size_t point_step = input_cloud.point_step;

    pcl::PCLPointCloud2 limited_cloud = input_cloud;
    limited_cloud.width = static_cast<std::uint32_t>(output_count);
    limited_cloud.height = 1;
    limited_cloud.row_step =
        static_cast<std::uint32_t>(output_count * point_step);
    limited_cloud.data.resize(output_count * point_step);

    for (std::size_t index = 0; index < output_count; ++index) {
      const std::size_t source_index = (index * point_count) / output_count;
      const std::size_t source_row = source_index / input_cloud.width;
      const std::size_t source_column = source_index % input_cloud.width;
      const std::size_t source_offset =
          source_row * input_cloud.row_step + source_column * point_step;
      const std::size_t output_offset = index * point_step;

      std::memcpy(limited_cloud.data.data() + output_offset,
                  input_cloud.data.data() + source_offset, point_step);
    }

    return limited_cloud;
  }

  void publish_cloud(
      const pcl::PCLPointCloud2 &pcl_cloud, const std_msgs::msg::Header &header,
      const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &pub) {
    sensor_msgs::msg::PointCloud2 ros_cloud;
    pcl_conversions::fromPCL(pcl_cloud, ros_cloud);
    ros_cloud.header = header;
    pub->publish(ros_cloud);
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);

  auto node = std::make_shared<ObstacleDetection>();

  try {
    rclcpp::spin(node);
  } catch (const std::exception &exception) {
    RCLCPP_ERROR(node->get_logger(), "Exception in main: %s", exception.what());
  }

  rclcpp::shutdown();
  return 0;
}
