#include "px4_local_pose_publisher/local_pose_publisher.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rcutils/logging.h>
#include <stdexcept>
#include <cmath>

namespace px4_local_pose_publisher
{

LocalPosePublisher::LocalPosePublisher(rclcpp::Node & node)
: LocalPositionMeasurementInterface(node, px4_ros2::PoseFrame::LocalNED, px4_ros2::VelocityFrame::LocalNED),
  _node(node)
{
  declareParameters();

  _timer = nullptr;

  RCLCPP_INFO(node.get_logger(), "Local pose publisher initialized!");
}

void LocalPosePublisher::declareParameters()
{
  // Проверяем, существует ли параметр перед объявлением
  if (!_node.has_parameter("publish_rate_hz")) {
    _node.declare_parameter("publish_rate_hz", 10.0);
  }
  
  if (!_node.has_parameter("use_sim_time")) {
    _node.declare_parameter("use_sim_time", false);
  }

  _publish_rate_hz = _node.get_parameter("publish_rate_hz").as_double();
  _use_sim_time = _node.get_parameter("use_sim_time").as_bool();
}

void LocalPosePublisher::startPublishing()
{
  if (_publish_rate_hz <= 0) {
    throw std::runtime_error("Invalid publish rate: must be greater than 0");
  }

  _timer = _node.create_wall_timer(
    std::chrono::duration<double>(1.0 / _publish_rate_hz),
    [this]() { updateLocalPosition(); }
  );

  RCLCPP_INFO(_node.get_logger(), "Started publishing local pose at %.1f Hz", _publish_rate_hz);
}

void LocalPosePublisher::stopPublishing()
{
  if (_timer) {
    _timer->cancel();
    _timer = nullptr;
    RCLCPP_INFO(_node.get_logger(), "Stopped publishing local pose");
  }
}

void LocalPosePublisher::updateLocalPosition()
{
  try {
    px4_ros2::LocalPositionMeasurement local_position_measurement {};

    // Use current time
    local_position_measurement.timestamp_sample = _node.get_clock()->now();

    // Example values - in a real application these would come from sensors or VIO
    static float x = 0.0f;
    static float y = 0.0f;
    static float z = -5.0f; // 5 meters altitude
    static float vx = 0.1f;
    static float vy = 0.1f;
    static float vz = 0.0f;

    // Update position (simple movement for demonstration)
    x += vx * (1.0f / _publish_rate_hz);
    y += vy * (1.0f / _publish_rate_hz);
    z += vz * (1.0f / _publish_rate_hz);

    // Position (optional - can be omitted if only velocity is available)
    local_position_measurement.position_xy = Eigen::Vector2f{x, y};
    local_position_measurement.position_xy_variance = Eigen::Vector2f{0.1f, 0.1f};

    local_position_measurement.position_z = z;
    local_position_measurement.position_z_variance = 0.05f;

    // Velocity
    local_position_measurement.velocity_xy = Eigen::Vector2f{vx, vy};
    local_position_measurement.velocity_xy_variance = Eigen::Vector2f{0.01f, 0.01f};

    local_position_measurement.velocity_z = vz;
    local_position_measurement.velocity_z_variance = 0.01f;

    // Attitude (quaternion: w, x, y, z)
    // For demonstration, use a simple rotation
    float roll = 0.001f * std::sin(x);
    float pitch = 0.0005f * std::cos(y);
    float yaw = 0.002f * x;

    // Convert RPY to quaternion
    float cy = std::cos(yaw * 0.5f);
    float sy = std::sin(yaw * 0.5f);
    float cp = std::cos(pitch * 0.5f);
    float sp = std::sin(pitch * 0.5f);
    float cr = std::cos(roll * 0.5f);
    float sr = std::sin(roll * 0.5f);

    local_position_measurement.attitude_quaternion = Eigen::Quaternionf(
      cr * cp * cy + sr * sp * sy,  // w
      sr * cp * cy - cr * sp * sy,  // x
      cr * sp * cy + sr * cp * sy,  // y
      cr * cp * sy - sr * sp * cy   // z
    );

    local_position_measurement.attitude_variance = Eigen::Vector3f{0.01f, 0.01f, 0.01f};

    // Send the measurement to PX4
    update(local_position_measurement);

    // ROS 2 Humble compatible debug logging
    RCLCPP_DEBUG(
      _node.get_logger(),
      "Sent position update: x=%.2f, y=%.2f, z=%.2f, vx=%.2f, vy=%.2f, vz=%.2f",
      x, y, z, vx, vy, vz);

  } catch (const px4_ros2::NavigationInterfaceInvalidArgument & e) {
    RCLCPP_ERROR_THROTTLE(
      _node.get_logger(),
      *_node.get_clock(), 1000, "Navigation interface error: %s", e.what());
  } catch (const std::exception & e) {
    RCLCPP_ERROR_THROTTLE(
      _node.get_logger(),
      *_node.get_clock(), 1000, "Exception caught: %s", e.what());
  }
}

LocalPosePublisherNode::LocalPosePublisherNode()
: Node("px4_local_pose_publisher")
{
  // Enable debug output if needed
  if (false) { // Set to true for debug output
    auto ret = rcutils_logging_set_logger_level(
      get_logger().get_name(), RCUTILS_LOG_SEVERITY_DEBUG);
    if (ret != RCUTILS_RET_OK) {
      RCLCPP_ERROR(get_logger(), "Error setting log severity: %s", rcutils_get_error_string().str);
      rcutils_reset_error();
    }
  }

  _interface = std::make_unique<LocalPosePublisher>(*this);

  // Register with PX4
  if (!_interface->doRegister()) {
    throw std::runtime_error("Failed to register with PX4 navigation interface");
  }

  RCLCPP_INFO(get_logger(), "Successfully registered with PX4");

  // Start publishing
  _interface->startPublishing();

  // Setup shutdown timer to gracefully stop publishing
  _shutdown_timer = this->create_wall_timer(
    100ms,
    [this]() {
      // This keeps the node alive and responsive
    });
}

LocalPosePublisherNode::~LocalPosePublisherNode()
{
  if (_interface) {
    _interface->stopPublishing();
  }
}

} // namespace px4_local_pose_publisher

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    auto node = std::make_shared<px4_local_pose_publisher::LocalPosePublisherNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("main"), "Exception caught: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
}