#include "px4_local_pose_publisher/pose_subscriber_tf2.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rcutils/logging.h>
#include <stdexcept>
#include <cmath>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

namespace px4_local_pose_publisher
{

  
VpePublisher::VpePublisher(rclcpp::Node & node)
: LocalPositionMeasurementInterface(node, px4_ros2::PoseFrame::LocalNED, px4_ros2::VelocityFrame::Unknown),
  node_(node),
  is_running_(false),
  has_valid_data_(false),
  last_data_time_(0),
  last_offset_reset_time_(0),
  offset_initialized_(false),
  reset_flag_(true),
  have_last_valid_base_link_(false)
{
  RCLCPP_INFO(node_.get_logger(), "Initializing VPE Publisher (ROS 2 Humble)");

  declareParameters();
  setupSubscriptions();

  // Initialize TF
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_.get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(node_);

  // Initialize timers (will be created in start())
  timer_ = nullptr;
  offset_timer_ = nullptr;

  // Initialize offset
  offset_.setIdentity();

  RCLCPP_INFO(node_.get_logger(), "VPE Publisher initialized. Waiting for data...");
}

VpePublisher::~VpePublisher()
{
  stop();
}

void VpePublisher::declareParameters()
{
  // Topic parameters
  node_.declare_parameter("pose_cov_topic", "aruco_map/pose_cov");
  node_.declare_parameter("vehicle_odometry_topic", "/fmu/out/vehicle_odometry");

  // Frame parameters
  node_.declare_parameter("camera_frame_id", "main_camera_optical");
  node_.declare_parameter("base_link_frame_id", "base_link");
  node_.declare_parameter("world_frame_id", "map");
  node_.declare_parameter("aruco_map_frame_id", "aruco_map_detected");
  node_.declare_parameter("offset_frame_id", "aruco_map");

  // Behavior parameters
  node_.declare_parameter("use_tf_for_pose", false);
  node_.declare_parameter("publish_rate_hz", 30.0);
  node_.declare_parameter("offset_timeout", OFFSET_TIMEOUT_DEFAULT);
  node_.declare_parameter("data_timeout_sec", DATA_TIMEOUT_DEFAULT);
  node_.declare_parameter("fallback_variance", FALLBACK_VARIANCE_DEFAULT);
  node_.declare_parameter("max_allowed_variance", MAX_ALLOWED_VARIANCE_DEFAULT);

  node_.declare_parameter("offset_update_rate_hz", 1.0);
  node_.declare_parameter("sync_buffer_size", 10);   // размер буфера для хранения сообщений

  // Load parameters
  pose_cov_topic_ = node_.get_parameter("pose_cov_topic").as_string();
  vehicle_odometry_topic_ = node_.get_parameter("vehicle_odometry_topic").as_string();

  camera_frame_id_ = node_.get_parameter("camera_frame_id").as_string();
  base_link_frame_id_ = node_.get_parameter("base_link_frame_id").as_string();
  world_frame_id_ = node_.get_parameter("world_frame_id").as_string();
  aruco_map_frame_id_ = node_.get_parameter("aruco_map_frame_id").as_string();
  offset_frame_id_ = node_.get_parameter("offset_frame_id").as_string();

  use_tf_for_pose_ = node_.get_parameter("use_tf_for_pose").as_bool();
  publish_rate_hz_ = node_.get_parameter("publish_rate_hz").as_double();
  offset_update_rate_hz_ = node_.get_parameter("offset_update_rate_hz").as_double();
  offset_timeout_ = node_.get_parameter("offset_timeout").as_double();
  data_timeout_sec_ = node_.get_parameter("data_timeout_sec").as_double();
  fallback_variance_ = node_.get_parameter("fallback_variance").as_double();
  max_allowed_variance_ = node_.get_parameter("max_allowed_variance").as_double();

  buffer_size_ = node_.get_parameter("sync_buffer_size").as_int();
}

void VpePublisher::setupSubscriptions()
{
  // Subscribe to pose with covariance (ArUco)
  pose_cov_sub_ = node_.create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    pose_cov_topic_, 10,
    std::bind(&VpePublisher::poseCovCallback, this, std::placeholders::_1));
  RCLCPP_INFO(node_.get_logger(), "Subscribed to pose with covariance: %s", pose_cov_topic_.c_str());

  // Subscribe to vehicle odometry from PX4
  vehicle_odometry_sub_ = node_.create_subscription<px4_msgs::msg::VehicleOdometry>(
    vehicle_odometry_topic_, rclcpp::QoS(10).best_effort(),
    std::bind(&VpePublisher::vehicleOdometryCallback, this, std::placeholders::_1));
  RCLCPP_INFO(node_.get_logger(), "Subscribed to vehicle odometry: %s", vehicle_odometry_topic_.c_str());
}

void VpePublisher::start()
{
  if (publish_rate_hz_ <= 0) {
    throw std::runtime_error("Invalid publish rate: must be greater than 0");
  }
  if (offset_update_rate_hz_ <= 0) {
    throw std::runtime_error("Invalid offset update rate: must be greater than 0");
  }

  timer_ = node_.create_wall_timer(
    std::chrono::duration<double>(1.0 / publish_rate_hz_),
    std::bind(&VpePublisher::timerCallback, this));

  offset_timer_ = node_.create_wall_timer(
    std::chrono::duration<double>(1.0 / offset_update_rate_hz_),
    std::bind(&VpePublisher::offsetTimerCallback, this));

  is_running_ = true;
  RCLCPP_INFO(node_.get_logger(), "VPE Publisher started: main rate %.1f Hz, offset rate %.1f Hz",
              publish_rate_hz_, offset_update_rate_hz_);
}

void VpePublisher::stop()
{
  if (timer_) {
    timer_->cancel();
    timer_ = nullptr;
  }
  if (offset_timer_) {
    offset_timer_->cancel();
    offset_timer_ = nullptr;
  }
  is_running_ = false;
  RCLCPP_INFO(node_.get_logger(), "VPE Publisher stopped");
}

uint64_t VpePublisher::getTimestamp()
{
  return static_cast<uint64_t>(node_.now().nanoseconds() / 1000);
}

void VpePublisher::poseCovCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
  // Check data quality using covariance
  double position_variance = std::max({msg->pose.covariance[0],
                                        msg->pose.covariance[7],
                                        msg->pose.covariance[14]});

  if (position_variance > max_allowed_variance_) {
    RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 1000,
                        "High position variance: %.2f > %.2f, ignoring pose",
                        position_variance, max_allowed_variance_);
    return;
  }

  std::lock_guard<std::mutex> lock(data_mutex_);
  pose_buffer_.push_back(msg);
  if (pose_buffer_.size() > buffer_size_) {
    pose_buffer_.pop_front();
  }
  has_valid_data_ = true;
  last_data_time_ = getTimestamp();
}

void VpePublisher::vehicleOdometryCallback(const px4_msgs::msg::VehicleOdometry::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  odom_buffer_.push_back(msg);
  if (odom_buffer_.size() > buffer_size_) {
    odom_buffer_.pop_front();
  }
}

void VpePublisher::offsetTimerCallback()
{
  if (!is_running_) {
    return;
  }

  const uint64_t current_time = getTimestamp();

  // Определяем, нужно ли пересчитать offset
  bool need_compute = reset_flag_ || !offset_initialized_;

  if (!need_compute && offset_initialized_) {
    double time_since_offset = (current_time - last_offset_reset_time_) / 1e6;
    bool has_recent_aruco_data = (current_time - last_data_time_) / 1e6 < data_timeout_sec_;

    if (time_since_offset > offset_timeout_ && has_recent_aruco_data) {
      RCLCPP_WARN(node_.get_logger(),
        "Offset timeout (%.1fs > %.1fs) with recent data, resetting...",
        time_since_offset, offset_timeout_);
      need_compute = true;
    }
  }

  if (need_compute) {
    if (computeOffset()) {
      reset_flag_ = false;
      offset_initialized_ = true;
      last_offset_reset_time_ = current_time;
      RCLCPP_INFO(node_.get_logger(), "Offset computed successfully");
    }
  }
}

bool VpePublisher::computeOffset()
{
  // Блокируем мьютекс и берём последние сообщения из буферов
  geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr pose_msg;
  px4_msgs::msg::VehicleOdometry::SharedPtr odom_msg;
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (pose_buffer_.empty() || odom_buffer_.empty()) {
      RCLCPP_DEBUG(node_.get_logger(), "Cannot compute offset: missing data");
      return false;
    }
    pose_msg = pose_buffer_.back();
    odom_msg = odom_buffer_.back();
  }

  try {
    // Pose from aruco_loc is T_world_camera (camera in aruco_map frame). We need T_camera_arucomap.
    tf2::Transform T_world_camera = poseMsgToTf(pose_msg->pose.pose);
    tf2::Transform T_camera_arucomap = T_world_camera.inverse();

    if (odom_msg->pose_frame != px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED) {
      RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 5000,
                          "Odometry pose frame is not NED (%d), assuming NED", odom_msg->pose_frame);
    }

    // Данные одометрии в NED
    Eigen::Vector3f pos_ned(odom_msg->position[0], odom_msg->position[1], odom_msg->position[2]);
    tf2::Quaternion q_ned_body(odom_msg->q[1], odom_msg->q[2], odom_msg->q[3], odom_msg->q[0]); // (x, y, z, w)

    // Преобразование NED -> ENU с помощью библиотеки
    Eigen::Vector3d pos_ned_d = pos_ned.cast<double>();
    Eigen::Vector3d pos_enu_d = ned_to_enu_local_frame(pos_ned_d);
    Eigen::Vector3f pos_enu = pos_enu_d.cast<float>();

    Eigen::Quaterniond q_ned_body_d(q_ned_body.w(), q_ned_body.x(),
                                     q_ned_body.y(), q_ned_body.z());
    Eigen::Quaterniond q_enu_body_d = ned_to_enu_orientation(q_ned_body_d);
    tf2::Quaternion q_enu_body(q_enu_body_d.x(), q_enu_body_d.y(),
                                q_enu_body_d.z(), q_enu_body_d.w());

    // Полная трансформация world (ENU) -> base_link
    tf2::Transform T_world_base_enu;
    T_world_base_enu.setOrigin(tf2::Vector3(pos_enu.x(), pos_enu.y(), pos_enu.z()));
    T_world_base_enu.setRotation(q_enu_body);

    // Получение camera->base_link из TF
    geometry_msgs::msg::TransformStamped camera_base_tf;
    try {
      camera_base_tf = tf_buffer_->lookupTransform(
        camera_frame_id_, base_link_frame_id_, tf2::TimePointZero);
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN(node_.get_logger(), "TF lookup failed: %s", e.what());
      return false;
    }

    tf2::Transform T_camera_base;
    tf2::fromMsg(camera_base_tf.transform, T_camera_base);

    // Вычисление оффсета: world -> aruco_map
    tf2::Transform T_base_camera = T_camera_base.inverse();
    tf2::Transform T_world_arucomap = T_world_base_enu * T_base_camera * T_camera_arucomap;

    offset_ = T_world_arucomap;
    offset_initialized_ = true;

    // Публикация динамического TF (world -> offset_frame)
    geometry_msgs::msg::TransformStamped offset_tf;
    offset_tf.header.stamp = node_.now();
    offset_tf.header.frame_id = world_frame_id_;
    offset_tf.child_frame_id = offset_frame_id_;
    offset_tf.transform = tf2::toMsg(offset_);
    tf_broadcaster_->sendTransform(offset_tf);

    last_offset_reset_time_ = getTimestamp();

    RCLCPP_INFO(node_.get_logger(), "Offset computed and published as dynamic TF: %s -> %s",
                world_frame_id_.c_str(), offset_frame_id_.c_str());
    RCLCPP_INFO(node_.get_logger(), "Offset translation: [%.2f, %.2f, %.2f]",
                offset_.getOrigin().x(), offset_.getOrigin().y(), offset_.getOrigin().z());

    return true;

  } catch (const std::exception& e) {
    RCLCPP_ERROR(node_.get_logger(), "Error computing offset: %s", e.what());
    return false;
  }
}

void VpePublisher::applyOffset(tf2::Transform& transform)
{
  if (!offset_initialized_) {
    return;
  }
  // transform на входе: T_camera_arucomap
  // T_world_camera = offset_ * T_arucomap_camera, где T_arucomap_camera = transform.inverse()
  tf2::Transform T_arucomap_camera = transform.inverse();
  tf2::Transform T_world_camera = offset_ * T_arucomap_camera;
  transform = T_world_camera;
}

void VpePublisher::timerCallback()
{
  if (!is_running_) {
    return;
  }

  const uint64_t current_time = getTimestamp();
  const double time_since_last_data = (current_time - last_data_time_) / 1e6;

  // Если нет данных дольше таймаута – fallback
  if (time_since_last_data > data_timeout_sec_ || !has_valid_data_) {
    RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 1000,
      "No pose data for %.2f seconds. Sending fallback.", time_since_last_data);
    sendFallbackData();
    return;
  }

  try {
    // Берём последнее измерение позы (самое свежее)
    geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr pose_cov;
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      if (pose_buffer_.empty()) {
        sendFallbackData();
        return;
      }
      pose_cov = pose_buffer_.back();
    }

    tf2::Transform T_world_camera = poseMsgToTf(pose_cov->pose.pose);
    tf2::Transform T_camera_arucomap = T_world_camera.inverse();
    tf2::Transform T_world_camera_enu = T_camera_arucomap;
    if (offset_initialized_) {
      applyOffset(T_world_camera_enu);
    } else {
      RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 1000,
                          "Offset not initialized, using visual pose directly");
    }

    // Получение camera->base_link из TF
    geometry_msgs::msg::TransformStamped camera_base_tf;
    try {
      camera_base_tf = tf_buffer_->lookupTransform(
        camera_frame_id_, base_link_frame_id_, tf2::TimePointZero);
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 1000,
                          "TF lookup failed: %s", e.what());
      sendFallbackData();
      return;
    }

    tf2::Transform T_camera_base;
    tf2::fromMsg(camera_base_tf.transform, T_camera_base);

    // Поза base_link в ENU
    tf2::Transform T_world_base_enu = T_world_camera_enu * T_camera_base;

    // Конвертация ENU -> NED для PX4
    tf2::Vector3 pos_enu = T_world_base_enu.getOrigin();
    tf2::Quaternion q_enu_body = T_world_base_enu.getRotation();

    Eigen::Vector3d pos_enu_d(pos_enu.x(), pos_enu.y(), pos_enu.z());
    Eigen::Vector3d pos_ned_d = enu_to_ned_local_frame(pos_enu_d);
    Eigen::Vector3f pos_ned = pos_ned_d.cast<float>();

    Eigen::Quaterniond q_enu_body_d(q_enu_body.w(), q_enu_body.x(),
                                     q_enu_body.y(), q_enu_body.z());
    Eigen::Quaterniond q_ned_body_d = enu_to_ned_orientation(q_enu_body_d);
    tf2::Quaternion q_ned_body(q_ned_body_d.x(), q_ned_body_d.y(),
                                q_ned_body_d.z(), q_ned_body_d.w());

    // Извлечение ковариации из исходного сообщения
    float pos_var_x = pose_cov->pose.covariance[0];
    float pos_var_y = pose_cov->pose.covariance[7];
    float pos_var_z = pose_cov->pose.covariance[14];
    float att_var_roll = pose_cov->pose.covariance[21];
    float att_var_pitch = pose_cov->pose.covariance[28];
    float att_var_yaw = pose_cov->pose.covariance[35];

    // Формирование измерения для PX4
    px4_ros2::LocalPositionMeasurement measurement{};
    measurement.timestamp_sample = pose_cov->header.stamp;
    measurement.position_xy = Eigen::Vector2f(pos_ned.x(), pos_ned.y());
    measurement.position_xy_variance = Eigen::Vector2f(pos_var_x, pos_var_y);
    measurement.position_z = pos_ned.z();
    measurement.position_z_variance = pos_var_z;
    measurement.attitude_quaternion = Eigen::Quaternionf(q_ned_body.w(), q_ned_body.x(),
                                                          q_ned_body.y(), q_ned_body.z());
    measurement.attitude_variance = Eigen::Vector3f(att_var_roll, att_var_pitch, att_var_yaw);

    // update(measurement);

    // Сохраняем последнюю валидную позу base_link для fallback
    last_valid_base_link_pose_enu_ = T_world_base_enu;
    last_valid_base_link_time_ = current_time;
    have_last_valid_base_link_ = true;

  } catch (const std::exception& e) {
    RCLCPP_ERROR_THROTTLE(node_.get_logger(), *node_.get_clock(), 1000,
      "Exception in timer callback: %s", e.what());
    sendFallbackData();
  }
}

void VpePublisher::sendFallbackData()
{
  px4_ros2::LocalPositionMeasurement fallback_measurement{};
  fallback_measurement.timestamp_sample = node_.now();

  // Переменные для позы в NED
  Eigen::Vector3f pos_ned(0.0f, 0.0f, 0.0f);
  Eigen::Quaternionf quat_ned = Eigen::Quaternionf::Identity();
  float pos_var_x = fallback_variance_;
  float pos_var_y = fallback_variance_;
  float pos_var_z = fallback_variance_;
  float att_var_roll = 0.1f;
  float att_var_pitch = 0.1f;
  float att_var_yaw = 0.1f;

  bool have_fallback_pose = false;
  const uint64_t current_time = getTimestamp();

  // 1. Попытка использовать сохранённую позу base_link (если свежая)
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    if (have_last_valid_base_link_ && (current_time - last_valid_base_link_time_) / 1e6 < data_timeout_sec_) {
      tf2::Transform T_world_base_enu = last_valid_base_link_pose_enu_;
      tf2::Vector3 pos_enu = T_world_base_enu.getOrigin();
      tf2::Quaternion q_enu_body = T_world_base_enu.getRotation();

      Eigen::Vector3d pos_enu_d(pos_enu.x(), pos_enu.y(), pos_enu.z());
      Eigen::Vector3d pos_ned_d = enu_to_ned_local_frame(pos_enu_d);
      pos_ned = pos_ned_d.cast<float>();

      Eigen::Quaterniond q_enu_body_d(q_enu_body.w(), q_enu_body.x(),
                                       q_enu_body.y(), q_enu_body.z());
      Eigen::Quaterniond q_ned_body_d = enu_to_ned_orientation(q_enu_body_d);
      quat_ned = Eigen::Quaternionf(q_ned_body_d.w(), q_ned_body_d.x(),
                                     q_ned_body_d.y(), q_ned_body_d.z());

      // Увеличиваем variance
      pos_var_x = fallback_variance_ * 10.0f;
      pos_var_y = fallback_variance_ * 10.0f;
      pos_var_z = fallback_variance_ * 10.0f;
      att_var_roll = 0.1f * 10.0f;
      att_var_pitch = 0.1f * 10.0f;
      att_var_yaw = 0.1f * 10.0f;

      have_fallback_pose = true;
    }
  }

  // 2. Если нет сохранённой позы, пробуем вычислить из последнего измерения камеры
  if (!have_fallback_pose) {
    geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr last_pose_cov;
    tf2::Transform current_offset;
    bool offset_valid = false;
    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      if (!pose_buffer_.empty()) {
        last_pose_cov = pose_buffer_.back();
      }
      if (offset_initialized_) {
        current_offset = offset_;
        offset_valid = true;
      }
    }

    if (last_pose_cov && offset_valid) {
      try {
        tf2::Transform T_world_camera = poseMsgToTf(last_pose_cov->pose.pose);
        tf2::Transform T_camera_arucomap = T_world_camera.inverse();
        tf2::Transform T_world_camera_enu = T_camera_arucomap;
        applyOffset(T_world_camera_enu);  // camera -> world (ENU)

        // Получение camera->base_link из TF
        geometry_msgs::msg::TransformStamped camera_base_tf;
        bool tf_ok = false;
        try {
          camera_base_tf = tf_buffer_->lookupTransform(
            camera_frame_id_, base_link_frame_id_, tf2::TimePointZero);
          tf_ok = true;
        } catch (const tf2::TransformException& e) {
          RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 1000,
              "TF lookup failed in fallback: %s", e.what());
        }

        tf2::Transform T_world_base_enu;
        if (tf_ok) {
          tf2::Transform T_camera_base;
          tf2::fromMsg(camera_base_tf.transform, T_camera_base);
          T_world_base_enu = T_world_camera_enu * T_camera_base;
        } else {
          // Если TF нет, используем позу камеры как base_link (менее точно)
          RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 1000,
              "No TF camera->base_link in fallback, using camera pose as base_link");
          T_world_base_enu = T_world_camera_enu;
        }

        tf2::Vector3 pos_enu = T_world_base_enu.getOrigin();
        tf2::Quaternion q_enu_body = T_world_base_enu.getRotation();

        Eigen::Vector3d pos_enu_d(pos_enu.x(), pos_enu.y(), pos_enu.z());
        Eigen::Vector3d pos_ned_d = enu_to_ned_local_frame(pos_enu_d);
        pos_ned = pos_ned_d.cast<float>();

        Eigen::Quaterniond q_enu_body_d(q_enu_body.w(), q_enu_body.x(),
                                         q_enu_body.y(), q_enu_body.z());
        Eigen::Quaterniond q_ned_body_d = enu_to_ned_orientation(q_enu_body_d);
        quat_ned = Eigen::Quaternionf(q_ned_body_d.w(), q_ned_body_d.x(),
                                       q_ned_body_d.y(), q_ned_body_d.z());

        // Увеличиваем variance в 10 раз от последней ковариации
        pos_var_x = last_pose_cov->pose.covariance[0] * 10.0f;
        pos_var_y = last_pose_cov->pose.covariance[7] * 10.0f;
        pos_var_z = last_pose_cov->pose.covariance[14] * 10.0f;
        att_var_roll = last_pose_cov->pose.covariance[21] * 10.0f;
        att_var_pitch = last_pose_cov->pose.covariance[28] * 10.0f;
        att_var_yaw = last_pose_cov->pose.covariance[35] * 10.0f;

        have_fallback_pose = true;
      } catch (const std::exception& e) {
        RCLCPP_ERROR_THROTTLE(node_.get_logger(), *node_.get_clock(), 1000,
            "Exception in fallback pose computation: %s", e.what());
      }
    }
  }

  // 3. Если ничего не получилось – используем нули
  if (!have_fallback_pose) {
    RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 1000,
        "No valid pose data for fallback, sending zeros with high variance");
    pos_ned.setZero();
    quat_ned.setIdentity();
    pos_var_x = fallback_variance_;
    pos_var_y = fallback_variance_;
    pos_var_z = fallback_variance_;
    att_var_roll = 0.1f;
    att_var_pitch = 0.1f;
    att_var_yaw = 0.1f;
  }


  // Заполнение измерения для PX4
  fallback_measurement.position_xy = Eigen::Vector2f(pos_ned.x(), pos_ned.y());
  fallback_measurement.position_z = pos_ned.z();
  fallback_measurement.attitude_quaternion = quat_ned;
  fallback_measurement.position_xy_variance = Eigen::Vector2f(pos_var_x, pos_var_y);
  fallback_measurement.position_z_variance = pos_var_z;
  fallback_measurement.attitude_variance = Eigen::Vector3f(att_var_roll, att_var_pitch, att_var_yaw);

  try {
    // update(fallback_measurement);
    RCLCPP_WARN_THROTTLE(node_.get_logger(), *node_.get_clock(), 1000,
        "Sent fallback data using %s", have_fallback_pose ? "last known pose" : "zeros");
  } catch (const std::exception& e) {
    RCLCPP_ERROR_THROTTLE(node_.get_logger(), *node_.get_clock(), 1000,
        "Failed to send fallback: %s", e.what());
  }
}

void VpePublisher::resetOffset()
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  reset_flag_ = true;
  offset_initialized_ = false;
  last_offset_reset_time_ = getTimestamp();
  RCLCPP_INFO(node_.get_logger(), "Offset reset requested");
}

tf2::Transform VpePublisher::poseMsgToTf(const geometry_msgs::msg::Pose& pose)
{
  tf2::Transform tf;
  tf.setOrigin(tf2::Vector3(pose.position.x, pose.position.y, pose.position.z));
  tf.setRotation(tf2::Quaternion(pose.orientation.x, pose.orientation.y,
                                  pose.orientation.z, pose.orientation.w));
  return tf;
}

geometry_msgs::msg::Pose VpePublisher::tfToPoseMsg(const tf2::Transform& tf)
{
  geometry_msgs::msg::Pose pose;
  pose.position.x = tf.getOrigin().x();
  pose.position.y = tf.getOrigin().y();
  pose.position.z = tf.getOrigin().z();
  pose.orientation.x = tf.getRotation().x();
  pose.orientation.y = tf.getRotation().y();
  pose.orientation.z = tf.getRotation().z();
  pose.orientation.w = tf.getRotation().w();
  return pose;
}

// =========================== Node implementation ===========================

VpePublisherNode::VpePublisherNode()
: Node("vpe_publisher")
{
  // Enable debug output if needed (set to true for detailed debug)
  if (false) {
    auto ret = rcutils_logging_set_logger_level(
      get_logger().get_name(), RCUTILS_LOG_SEVERITY_DEBUG);
    if (ret != RCUTILS_RET_OK) {
      RCLCPP_ERROR(get_logger(), "Error setting log severity: %s", rcutils_get_error_string().str);
      rcutils_reset_error();
    }
  }

  RCLCPP_INFO(get_logger(), "Starting VPE Publisher Node for ROS 2 Humble");

  interface_ = std::make_unique<VpePublisher>(*this);

  if (!interface_->doRegister()) {
    throw std::runtime_error("Failed to register with PX4 navigation interface");
  }

  RCLCPP_INFO(get_logger(), "Successfully registered with PX4");

  interface_->start();

  // Keep node alive
  shutdown_timer_ = this->create_wall_timer(
    100ms, [this]() {});
}

VpePublisherNode::~VpePublisherNode()
{
  if (interface_) {
    interface_->stop();
  }
}

} // namespace px4_local_pose_publisher

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  try {
    auto node = std::make_shared<px4_local_pose_publisher::VpePublisherNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("main"), "Exception caught: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
}