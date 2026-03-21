#pragma once

#include <rclcpp/rclcpp.hpp>
#include <px4_ros2/navigation/experimental/local_position_measurement_interface.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>
#include <Eigen/Geometry>
#include <px4_ros_com/frame_transforms.h>
#include <mutex>
#include <chrono>
#include <string>
#include <memory>
#include <deque>

using namespace std::chrono_literals;
using namespace px4_ros_com::frame_transforms;

namespace px4_local_pose_publisher
{

class VpePublisher : public px4_ros2::LocalPositionMeasurementInterface
{
public:
  explicit VpePublisher(rclcpp::Node & node);
  ~VpePublisher();

  void start();
  void stop();

private:
  uint64_t getTimestamp();  // микросекунды

  void declareParameters();
  void setupSubscriptions();

  // Callbacks
  void poseCovCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
  void vehicleOdometryCallback(const px4_msgs::msg::VehicleOdometry::SharedPtr msg);
  void timerCallback();
  void offsetTimerCallback();

  // Core functions
  void resetOffset();
  bool computeOffset();
  void applyOffset(tf2::Transform& transform);
  void sendFallbackData();

  // TF utilities
  tf2::Transform poseMsgToTf(const geometry_msgs::msg::Pose& pose);
  geometry_msgs::msg::Pose tfToPoseMsg(const tf2::Transform& tf);

  // Node reference
  rclcpp::Node & node_;

  // Subscriptions
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_cov_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr vehicle_odometry_sub_;

  // Publishers
  // vio_data_pub_ удалён: топик больше не используется

  // Timers
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr offset_timer_;

  // TF
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // Data buffers (простые очереди сообщений)
  std::mutex data_mutex_;
  std::deque<geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr> pose_buffer_;
  std::deque<px4_msgs::msg::VehicleOdometry::SharedPtr> odom_buffer_;

  // State (время в микросекундах)
  bool is_running_;
  bool has_valid_data_;
  uint64_t last_data_time_;               // время последней полученной позы (мкс)
  uint64_t last_offset_reset_time_;       // время последнего сброса/вычисления оффсета (мкс)

  // Offset management
  tf2::Transform offset_;                 // world (map) -> aruco_map
  bool offset_initialized_;
  bool reset_flag_;

  // Last valid base_link pose (ENU) for fallback
  tf2::Transform last_valid_base_link_pose_enu_;
  uint64_t last_valid_base_link_time_;    // время сохранения (мкс)
  bool have_last_valid_base_link_{false};

  // Parameters
  std::string pose_cov_topic_;
  std::string vehicle_odometry_topic_;
  std::string camera_frame_id_;
  std::string base_link_frame_id_;
  std::string world_frame_id_;
  std::string aruco_map_frame_id_;
  std::string offset_frame_id_;

  double publish_rate_hz_;
  double offset_update_rate_hz_;
  double offset_timeout_;
  double data_timeout_sec_;
  float fallback_variance_;
  float max_allowed_variance_;

  // Размер буфера (сколько сообщений хранить)
  size_t buffer_size_;

  // Default values
  static constexpr double OFFSET_TIMEOUT_DEFAULT = 3.0;
  static constexpr double DATA_TIMEOUT_DEFAULT = 0.5;
  static constexpr float FALLBACK_VARIANCE_DEFAULT = 0.5f;
  static constexpr float MAX_ALLOWED_VARIANCE_DEFAULT = 1.0f;
};

class VpePublisherNode : public rclcpp::Node
{
public:
  VpePublisherNode();
  ~VpePublisherNode();

private:
  std::unique_ptr<VpePublisher> interface_;
  rclcpp::TimerBase::SharedPtr shutdown_timer_;
};

} // namespace px4_local_pose_publisher