#!/usr/bin/env bash
set -euo pipefail

cd ~/sverk_ws
source install/setup.bash

# Change only these if your camera topics are different
IMAGE_TOPIC="${IMAGE_TOPIC:-/main_camera/image_raw}"
CAMERA_INFO_TOPIC="${CAMERA_INFO_TOPIC:-/main_camera/camera_info}"

MAP_FILE="${MAP_FILE:-$HOME/sverk_ws/src/sverk_drone/odometry/aruco/aruco_map/config/markers.txt}"
MARKER_SIZE="${MARKER_SIZE:-0.25}"
CAMERA_FRAME="${CAMERA_FRAME:-main_camera_optical}"
WORLD_FRAME="${WORLD_FRAME:-map}"
BASE_LINK_FRAME="${BASE_LINK_FRAME:-base_link}"

cleanup() {
  echo
  echo "[cleanup] stopping launched processes..."
  jobs -p | xargs -r kill
}
trap cleanup EXIT INT TERM

echo "[1/4] aruco_map"
ros2 launch aruco_map aruco_map.launch.py \
  mode:=debug \
  frame_id:=${WORLD_FRAME} \
  marker_size:=${MARKER_SIZE} \
  topic_name:=map_markers \
  map_file:=${MAP_FILE} &
sleep 2

echo "[2/4] static TF base_link -> camera"
ros2 run tf2_ros static_transform_publisher \
  0 0 0 \
  -0.707 -0.7071 0.0 0.0 \
  ${BASE_LINK_FRAME} ${CAMERA_FRAME} &
sleep 1

echo "[3/4] aruco_detect"
ros2 launch aruco_det_loc aruco_detect.launch.py \
  mode:=debug \
  map_markers_topic:=/map_markers \
  image_topic:=${IMAGE_TOPIC} \
  camera_info_topic:=${CAMERA_INFO_TOPIC} \
  parent_frame_id:=${CAMERA_FRAME} \
  marker_size:=${MARKER_SIZE} \
  dictionary_id:=3 \
  estimate_marker_pose:=true \
  debug_image_topic:=/aruco_det/debug_image \
  world_debug_image_topic:=/aruco_det/world_debug_image \
  pose_cov_topic:=/aruco_map/pose_cov &
sleep 2

echo "[4/4] aruco_loc"
ros2 launch aruco_det_loc aruco_loc.launch.py \
  markers_topic:=/markers \
  map_markers_topic:=/map_markers \
  camera_info_topic:=${CAMERA_INFO_TOPIC} \
  pose_topic:=/aruco_map/pose_cov \
  world_frame_id:=${WORLD_FRAME} \
  base_link_frame_id:=${BASE_LINK_FRAME} \
  camera_frame_id:=${CAMERA_FRAME} \
  publish_tf:=true \
  publish_static_markers_tf:=true \
  detect_individual_markers:=true \
  auto_flip:=false \
  pnp_min_used_markers:=3 &
sleep 2

echo

echo "Stack is up."
echo "Check markers:      ros2 topic echo /markers"
echo "Check pose:         ros2 topic echo /aruco_map/pose_cov"
echo "Debug image topic:  /aruco_det/debug_image"
echo "World debug topic:  /aruco_det/world_debug_image"
echo "Map debug topics:   /aruco_map/debug_image/plane_*"
echo
echo "Press Ctrl+C to stop everything."

wait
