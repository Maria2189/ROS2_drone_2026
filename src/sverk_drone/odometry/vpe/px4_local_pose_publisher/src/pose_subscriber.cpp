#include "px4_local_pose_publisher/pose_subscriber.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rcutils/logging.h>
#include <stdexcept>
#include <cmath>

namespace px4_local_pose_publisher
{

PoseSubscriber::PoseSubscriber(rclcpp::Node & node)
: LocalPositionMeasurementInterface(node, px4_ros2::PoseFrame::LocalNED, px4_ros2::VelocityFrame::LocalNED),
  _node(node),
  _has_valid_data(false),
  _is_running(false)
{
  declareParameters();
  
  // Subscribe to ENU pose topic
  _pose_sub = _node.create_subscription<geometry_msgs::msg::PoseStamped>(
    "/aruco_map/base_link_pose", 10,
    std::bind(&PoseSubscriber::poseCallback, this, std::placeholders::_1));
  
  _timer = nullptr;
  _last_data_time = _node.get_clock()->now();
  
  RCLCPP_INFO(_node.get_logger(), "Pose subscriber initialized. Waiting for data from '/aruco_map/base_link_pose' topic...");
}

void PoseSubscriber::declareParameters()
{
  // Проверяем, существуют ли параметры перед объявлением (для ROS 2 Humble)
  if (!_node.has_parameter("publish_rate_hz")) {
    _node.declare_parameter("publish_rate_hz", 30.0); // 30Hz for good responsiveness
  }
  
  if (!_node.has_parameter("use_sim_time")) {
    _node.declare_parameter("use_sim_time", false);
  }
  
  _publish_rate_hz = _node.get_parameter("publish_rate_hz").as_double();
  _use_sim_time = _node.get_parameter("use_sim_time").as_bool();
}

void PoseSubscriber::start()
{
  if (_publish_rate_hz <= 0) {
    throw std::runtime_error("Invalid publish rate: must be greater than 0");
  }

  _timer = _node.create_wall_timer(
    std::chrono::duration<double>(1.0 / _publish_rate_hz),
    std::bind(&PoseSubscriber::timerCallback, this));
  
  _is_running = true;
  RCLCPP_INFO(_node.get_logger(), "Pose subscriber started at %.1f Hz", _publish_rate_hz);
}

void PoseSubscriber::stop()
{
  if (_timer) {
    _timer->cancel();
    _timer = nullptr;
  }
  _is_running = false;
  RCLCPP_INFO(_node.get_logger(), "Pose subscriber stopped");
}

void PoseSubscriber::poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(_data_mutex);
  _latest_pose = msg;
  _last_data_time = _node.get_clock()->now();
  _has_valid_data = true;
  
  // ROS 2 Humble совместимая проверка уровня логгера
  RCLCPP_DEBUG(_node.get_logger(), "Received pose data: x=%.3f, y=%.3f, z=%.3f", 
              msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
}

void PoseSubscriber::timerCallback()
{
  if (!_is_running) {
    return;
  }

  const rclcpp::Time current_time = _node.get_clock()->now();
  const double time_since_last_data = (current_time - _last_data_time).seconds();
  
  // Safety check: if no data received within timeout, send fallback
  if (time_since_last_data > _data_timeout_sec || !_has_valid_data || !_latest_pose) {
    RCLCPP_WARN_THROTTLE(_node.get_logger(), *(_node.get_clock()), 1000,
      "No pose data received for %.2f seconds. Sending safety fallback data.", time_since_last_data);
    sendFallbackData();
    return;
  }

  try {
    px4_ros2::LocalPositionMeasurement local_position_measurement {};
    local_position_measurement.timestamp_sample = current_time;

    std::lock_guard<std::mutex> lock(_data_mutex);
    
    if (!_latest_pose) {
      sendFallbackData();
      return;
    }

    // Convert ENU position to NED
    const Eigen::Vector3f pos_enu(
      _latest_pose->pose.position.x,
      _latest_pose->pose.position.y, 
      _latest_pose->pose.position.z
    );
    
    const Eigen::Vector3f pos_ned = convertENUToNEDPosition(pos_enu);
    
    // Convert ENU orientation to NED
    const Eigen::Quaternionf quat_enu(
      _latest_pose->pose.orientation.w,
      _latest_pose->pose.orientation.x,
      _latest_pose->pose.orientation.y, 
      _latest_pose->pose.orientation.z
    );
    
    const Eigen::Quaternionf quat_ned = convertENUToNEDQuaternion(quat_enu);

    // Set position data
    local_position_measurement.position_xy = Eigen::Vector2f(pos_ned.x(), pos_ned.y());
    local_position_measurement.position_xy_variance = Eigen::Vector2f(0.01f, 0.01f); // Low variance for good data
    
    local_position_measurement.position_z = pos_ned.z();
    local_position_measurement.position_z_variance = 0.01f;

    // Set attitude data
    local_position_measurement.attitude_quaternion = quat_ned;
    local_position_measurement.attitude_variance = Eigen::Vector3f(0.001f, 0.001f, 0.001f); // Low variance

    // For velocity, set zero with medium variance
    local_position_measurement.velocity_xy = Eigen::Vector2f(0.0f, 0.0f);
    local_position_measurement.velocity_xy_variance = Eigen::Vector2f(0.1f, 0.1f);
    
    local_position_measurement.velocity_z = 0.0f;
    local_position_measurement.velocity_z_variance = 0.1f;

    // Send the measurement to PX4
    update(local_position_measurement);

    RCLCPP_DEBUG(_node.get_logger(), 
      "Sent NED position: x=%.3f, y=%.3f, z=%.3f, quat=(%.3f,%.3f,%.3f,%.3f)",
      pos_ned.x(), pos_ned.y(), pos_ned.z(),
      quat_ned.w(), quat_ned.x(), quat_ned.y(), quat_ned.z());

  } catch (const px4_ros2::NavigationInterfaceInvalidArgument & e) {
    RCLCPP_ERROR_THROTTLE(_node.get_logger(), *(_node.get_clock()), 1000, 
      "Navigation interface error: %s", std::string(e.what()).c_str());
    
    // Safety fallback on error
    sendFallbackData();
  } catch (const std::exception & e) {
    RCLCPP_ERROR_THROTTLE(_node.get_logger(), *(_node.get_clock()), 1000, 
      "Exception caught: %s", e.what());
    
    // Safety fallback on error
    sendFallbackData();
  }
}

void PoseSubscriber::sendFallbackData()
{
  px4_ros2::LocalPositionMeasurement fallback_measurement {};
  fallback_measurement.timestamp_sample = _node.get_clock()->now();

  // Safety fallback: use VERY HIGH variance values to indicate unreliable data
  fallback_measurement.position_xy_variance = Eigen::Vector2f(_fallback_variance, _fallback_variance);
  fallback_measurement.position_z_variance = _fallback_variance;
  
  // For attitude, also use high variance
  fallback_measurement.attitude_variance = Eigen::Vector3f(_fallback_variance, _fallback_variance, _fallback_variance);
  
  // Set velocity variance high
  fallback_measurement.velocity_xy_variance = Eigen::Vector2f(_fallback_variance, _fallback_variance);
  fallback_measurement.velocity_z_variance = _fallback_variance;

  // Do NOT set position, velocity, or attitude values - only set variances
  // PX4 will ignore measurements with extremely high variance and use other sources

  try {
    update(fallback_measurement);
    RCLCPP_WARN_THROTTLE(_node.get_logger(), *(_node.get_clock()), 1000,
      "Sent safety fallback data with HIGH variance (%.1f) - PX4 will ignore unreliable measurements", 
      static_cast<double>(_fallback_variance));
  } catch (const std::exception & e) {
    RCLCPP_ERROR_THROTTLE(_node.get_logger(), *(_node.get_clock()), 1000,
      "Failed to send fallback data: %s", e.what());
  }
}

Eigen::Quaternionf PoseSubscriber::convertENUToNEDQuaternion(const Eigen::Quaternionf & quat_enu)
{
  // ENU to NED conversion
  // Create rotation matrix for 180° rotation around Z-axis
  Eigen::Matrix3f R;
  R << 0, 1, 0,
       1, 0, 0,
       0, 0, -1;
  
  Eigen::Matrix3f R_ned = R * quat_enu.toRotationMatrix() * R.transpose();
  return Eigen::Quaternionf(R_ned);
}

Eigen::Vector3f PoseSubscriber::convertENUToNEDPosition(const Eigen::Vector3f & pos_enu)
{
  // ENU to NED: x_ned = y_enu, y_ned = x_enu, z_ned = -z_enu
  return Eigen::Vector3f(pos_enu.y(), pos_enu.x(), -pos_enu.z());
}

PoseSubscriberNode::PoseSubscriberNode()
: Node("px4_pose_subscriber")
{
  // Enable debug output if needed
  if (false) { // Set to true for detailed debug output
    auto ret = rcutils_logging_set_logger_level(
      get_logger().get_name(), RCUTILS_LOG_SEVERITY_DEBUG);
    if (ret != RCUTILS_RET_OK) {
      RCLCPP_ERROR(get_logger(), "Error setting log severity: %s", rcutils_get_error_string().str);
      rcutils_reset_error();
    }
  }

  _interface = std::make_unique<PoseSubscriber>(*this);

  // Register with PX4
  if (!_interface->doRegister()) {
    throw std::runtime_error("Failed to register with PX4 navigation interface");
  }

  RCLCPP_INFO(get_logger(), "Successfully registered with PX4");

  // Start processing
  _interface->start();

  // Setup shutdown timer
  _shutdown_timer = this->create_wall_timer(
    100ms,
    [this]() {
      // Keep node alive
    });
}

PoseSubscriberNode::~PoseSubscriberNode()
{
  if (_interface) {
    _interface->stop();
  }
}

} // namespace px4_local_pose_publisher

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    auto node = std::make_shared<px4_local_pose_publisher::PoseSubscriberNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("main"), "Exception caught: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
}