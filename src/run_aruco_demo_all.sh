#!/usr/bin/env bash
set -euo pipefail

IMAGE_TOPIC="${IMAGE_TOPIC:-/main_camera/image_raw}"
CAMERA_INFO_TOPIC="${CAMERA_INFO_TOPIC:-/main_camera/camera_info}"

cleanup() {
  jobs -p | xargs -r kill
}
trap cleanup EXIT INT TERM

IMAGE_TOPIC="${IMAGE_TOPIC}" CAMERA_INFO_TOPIC="${CAMERA_INFO_TOPIC}" "$HOME/run_aruco_stack.sh" &
STACK_PID=$!

sleep 8

cd ~/sverk_ws
source install/setup.bash
python3 src/sverk_drone/sverk_interfaces/examples/fly_aruco_route.py

wait ${STACK_PID}
