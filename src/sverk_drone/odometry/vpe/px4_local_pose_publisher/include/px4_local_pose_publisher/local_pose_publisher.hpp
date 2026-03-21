#pragma once

#include <rclcpp/rclcpp.hpp>
#include <px4_ros2/navigation/experimental/local_position_measurement_interface.hpp>
#include <Eigen/Dense>

using namespace std::chrono_literals; // NOLINT

namespace px4_local_pose_publisher
{

class LocalPosePublisher : public px4_ros2::LocalPositionMeasurementInterface
{
public:
  explicit LocalPosePublisher(rclcpp::Node & node);

  void startPublishing();
  void stopPublishing();

private:
  void updateLocalPosition();
  void declareParameters();

  rclcpp::TimerBase::SharedPtr _timer;
  rclcpp::Node & _node;

  // Parameters
  double _publish_rate_hz;
  bool _use_sim_time;
};

class LocalPosePublisherNode : public rclcpp::Node
{
public:
  LocalPosePublisherNode();
  ~LocalPosePublisherNode();

private:
  std::unique_ptr<LocalPosePublisher> _interface;
  rclcpp::TimerBase::SharedPtr _shutdown_timer;
};

} // namespace px4_local_pose_publisher