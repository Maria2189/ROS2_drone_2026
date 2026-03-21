cmake_minimum_required(VERSION 3.8)
project(px4_local_pose_publisher)

# Требуем C++17
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Werror=return-type)
endif()

# Найти все необходимые зависимости
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_ros2_cpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(px4_ros_com REQUIRED)

# Явно включить каталоги для Eigen
include_directories(
  include
  ${EIGEN3_INCLUDE_DIR}
)

# Создать исполняемый файл для эмуляции данных
add_executable(local_pose_publisher
  src/local_pose_publisher.cpp
)

# Создать исполняемый файл для подписки на реальные данные
add_executable(pose_subscriber
  src/pose_subscriber.cpp
)

add_executable(pose_subscriber_tf2
  src/pose_subscriber_tf2.cpp
)

# Настроить включаемые каталоги для обеих нод
target_include_directories(local_pose_publisher PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_include_directories(pose_subscriber PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_include_directories(pose_subscriber_tf2 PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# Указать заголовочные файлы для проверки на этапе компиляции
target_include_directories(local_pose_publisher PRIVATE
  include
  ${EIGEN3_INCLUDE_DIR}
)

target_include_directories(pose_subscriber PRIVATE
  include
  ${EIGEN3_INCLUDE_DIR}
)

target_include_directories(pose_subscriber_tf2 PRIVATE
  include
  ${EIGEN3_INCLUDE_DIR}
)

# Настроить зависимости для ноды эмуляции
ament_target_dependencies(local_pose_publisher
  rclcpp
  px4_ros2_cpp
  px4_msgs
  Eigen3
)

# Настроить зависимости для ноды подписки
ament_target_dependencies(pose_subscriber
  rclcpp
  px4_ros2_cpp
  px4_msgs
  geometry_msgs
  Eigen3
)

ament_target_dependencies(pose_subscriber_tf2
  rclcpp
  geometry_msgs
  tf2_ros
  tf2_geometry_msgs
  std_srvs
  px4_msgs
  px4_ros2_cpp
  px4_ros_com
)

# Установка исполняемых файлов
install(TARGETS local_pose_publisher pose_subscriber pose_subscriber_tf2
  DESTINATION lib/${PROJECT_NAME}
)

# Установка заголовочных файлов
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION include/${PROJECT_NAME}
)

# Установка launch файлов
install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# Тестирование
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_cppcheck_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  set(ament_cmake_flake8_FOUND TRUE)
  set(ament_cmake_pep257_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()