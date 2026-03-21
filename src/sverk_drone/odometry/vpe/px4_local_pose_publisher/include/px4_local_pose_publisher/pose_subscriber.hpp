#pragma once

#include <rclcpp/rclcpp.hpp>
#include <px4_ros2/navigation/experimental/local_position_measurement_interface.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <Eigen/Geometry>
#include <mutex>
#include <chrono>

using namespace std::chrono_literals;

namespace px4_local_pose_publisher
{

class PoseSubscriber : public px4_ros2::LocalPositionMeasurementInterface
{
public:
  explicit PoseSubscriber(rclcpp::Node & node);

  void start();
  void stop();

private:
  void poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  void timerCallback();
  void sendFallbackData();
  Eigen::Quaternionf convertENUToNEDQuaternion(const Eigen::Quaternionf & quat_enu);
  Eigen::Vector3f convertENUToNEDPosition(const Eigen::Vector3f & pos_enu);
  
  // ВАЖНО: добавляем объявление метода declareParameters
  void declareParameters();

  rclcpp::Node & _node;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr _pose_sub;
  rclcpp::TimerBase::SharedPtr _timer;
  
  // Safety parameters
  const double _data_timeout_sec = 0.5; // 500ms timeout for safety
  const float _fallback_variance = 100.0f; // Very high variance for fallback
  
  // Thread-safe data storage
  std::mutex _data_mutex;
  geometry_msgs::msg::PoseStamped::SharedPtr _latest_pose;
  rclcpp::Time _last_data_time;
  bool _has_valid_data;

  // Configuration parameters
  double _publish_rate_hz;
  bool _use_sim_time;
  bool _is_running;
};

class PoseSubscriberNode : public rclcpp::Node
{
public:
  PoseSubscriberNode();
  ~PoseSubscriberNode();

private:
  std::unique_ptr<PoseSubscriber> _interface;
  rclcpp::TimerBase::SharedPtr _shutdown_timer;
};

} // namespace px4_local_pose_publisher