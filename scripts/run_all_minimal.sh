#!/usr/bin/env bash
set -euo pipefail

set +u
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

LIDAR_PARAMS_FILE="${LIDAR_PARAMS_FILE:-${PROJECT_ROOT}/config/ydlidar_tmini.yaml}"
SLAM_PARAMS_FILE="${SLAM_PARAMS_FILE:-${PROJECT_ROOT}/slam_no_odom.yaml}"
RVIZ_CONFIG_FILE="${RVIZ_CONFIG_FILE:-${PROJECT_ROOT}/rviz/slam.rviz}"
BAUD_CANDIDATES="${BAUD_CANDIDATES:-230400}"
LIDAR_TYPE_CANDIDATES="${LIDAR_TYPE_CANDIDATES:-1}"
LIDAR_START_TIMEOUT_SEC="${LIDAR_START_TIMEOUT_SEC:-15}"

LIDAR_PID=""
TF1_PID=""
TF2_PID=""
SLAM_PID=""

kill_if_set() {
  local pid="${1:-}"
  if [[ -n "${pid}" ]]; then
    kill "${pid}" 2>/dev/null || true
  fi
}

detect_lidar_port() {
  if [[ -n "${LIDAR_PORT:-}" ]]; then
    echo "${LIDAR_PORT}"
    return 0
  fi

  if compgen -G "/dev/serial/by-id/*CP210*" > /dev/null; then
    ls /dev/serial/by-id/*CP210* | head -n 1
    return 0
  fi

  if [[ -e /dev/ttyUSB0 ]]; then
    echo /dev/ttyUSB0
    return 0
  fi

  if [[ -e /dev/ttyUSB1 ]]; then
    echo /dev/ttyUSB1
    return 0
  fi

  echo ""
}

start_lidar_node() {
  local baud="${1}"
  local lidar_type="${2}"
  ros2 run ydlidar_ros2_driver ydlidar_ros2_driver_node \
    --ros-args \
    --params-file "${LIDAR_PARAMS_FILE}" \
    -p "port:=${LIDAR_PORT}" \
    -p "baudrate:=${baud}" \
    -p "lidar_type:=${lidar_type}" &
  LIDAR_PID=$!
}

wait_for_scan() {
  local timeout_sec="${1}"
  local tries=$((timeout_sec * 2))
  local i=0
  while ((i < tries)); do
    if ros2 topic list 2>/dev/null | grep -qx "/scan"; then
      if timeout 2s ros2 topic echo /scan --once >/dev/null 2>&1; then
        return 0
      fi
    fi
    sleep 0.5
    i=$((i + 1))
  done
  return 1
}

cleanup() {
  kill_if_set "${LIDAR_PID}"
  kill_if_set "${TF1_PID}"
  kill_if_set "${TF2_PID}"
  kill_if_set "${SLAM_PID}"
  pkill -u "$(id -u)" -f ydlidar_ros2_driver_node || true
  pkill -u "$(id -u)" -f static_transform_publisher || true
  pkill -u "$(id -u)" -f slam_toolbox || true
}
trap cleanup EXIT INT TERM

# Stop any stale processes first.
pkill -u "$(id -u)" -f ydlidar_ros2_driver_node || true
pkill -u "$(id -u)" -f static_transform_publisher || true
pkill -u "$(id -u)" -f slam_toolbox || true
pkill -u "$(id -u)" -f rviz2 || true

LIDAR_PORT="$(detect_lidar_port)"
if [[ -z "${LIDAR_PORT}" ]]; then
  echo "FAIL: No LiDAR serial device found (/dev/ttyUSB* or /dev/serial/by-id/*CP210*)"
  exit 1
fi
echo "Using LiDAR port: ${LIDAR_PORT}"

echo "Trying LiDAR types: ${LIDAR_TYPE_CANDIDATES}"
echo "Trying LiDAR baud rates: ${BAUD_CANDIDATES}"
SCAN_READY=0
ACTIVE_BAUD=""
ACTIVE_LIDAR_TYPE=""
for lidar_type in ${LIDAR_TYPE_CANDIDATES}; do
  for baud in ${BAUD_CANDIDATES}; do
    echo "  -> testing lidar_type=${lidar_type} baud=${baud}"
    start_lidar_node "${baud}" "${lidar_type}"
    if wait_for_scan "${LIDAR_START_TIMEOUT_SEC}"; then
      SCAN_READY=1
      ACTIVE_BAUD="${baud}"
      ACTIVE_LIDAR_TYPE="${lidar_type}"
      break 2
    fi
    kill_if_set "${LIDAR_PID}"
    LIDAR_PID=""
    pkill -u "$(id -u)" -f ydlidar_ros2_driver_node || true
    sleep 0.4
  done
done

if [[ "${SCAN_READY}" -ne 1 ]]; then
  echo "FAIL: No valid /scan data from LiDAR on ${LIDAR_PORT}."
  echo "Tried baud rates: ${BAUD_CANDIDATES}"
  echo "Tried lidar types: ${LIDAR_TYPE_CANDIDATES}"
  echo "Check USB cable, power, and that no other process owns the port."
  exit 1
fi
echo "LiDAR stream is live at lidar_type=${ACTIVE_LIDAR_TYPE} baud=${ACTIVE_BAUD}."

ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 odom base_link &
TF1_PID=$!

ros2 run tf2_ros static_transform_publisher 0 0 0 0 0 0 base_link laser_frame &
TF2_PID=$!

ros2 launch slam_toolbox online_async_launch.py \
  "slam_params_file:=${SLAM_PARAMS_FILE}" &
SLAM_PID=$!

# Work around GPU/GLSL issues seen on some Pi desktop stacks.
export LIBGL_ALWAYS_SOFTWARE=1
export QT_OPENGL=software
if [[ -z "${DISPLAY:-}" ]]; then
  export DISPLAY=:0
fi
echo "Launching RViz on DISPLAY=${DISPLAY} with config ${RVIZ_CONFIG_FILE}"
exec rviz2 -d "${RVIZ_CONFIG_FILE}"
