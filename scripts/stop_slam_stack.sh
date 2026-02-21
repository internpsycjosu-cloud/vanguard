#!/usr/bin/env bash
set -euo pipefail

pkill -f ydlidar_ros2_driver_node || true
pkill -f static_transform_publisher || true
pkill -f slam_toolbox || true
pkill -f rviz2 || true
