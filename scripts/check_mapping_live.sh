#!/usr/bin/env bash
set -euo pipefail

set +u
source /opt/ros/jazzy/setup.bash
set -u

get_map_dims() {
  timeout 4s ros2 topic echo /map --once 2>/dev/null | awk '
    $1 == "width:" {w=$2}
    $1 == "height:" {h=$2}
    END {if (w != "" && h != "") print w " " h}
  '
}

get_map_stamp() {
  timeout 4s ros2 topic echo /map --once 2>/dev/null | awk '
    $1 == "sec:" && s == "" {s=$2}
    $1 == "nanosec:" && n == "" {n=$2}
    END {if (s != "" && n != "") print s "." n}
  '
}

echo "[1/3] Checking /scan topic rate..."
SCAN_RATE="$(timeout 6s ros2 topic hz /scan 2>/dev/null | awk '/average rate:/ {print $3; exit}')"
if [[ -z "${SCAN_RATE}" ]]; then
  echo "FAIL: could not read /scan rate"
  exit 1
fi
echo "OK: /scan average rate = ${SCAN_RATE} Hz"

echo "[2/3] Checking /map is published..."
MAP_DIMS_1="$(get_map_dims || true)"
MAP_STAMP_1="$(get_map_stamp || true)"
if [[ -z "${MAP_DIMS_1}" ]]; then
  echo "FAIL: /map not received"
  exit 1
fi
echo "OK: initial map size = ${MAP_DIMS_1}"
echo "OK: initial map stamp = ${MAP_STAMP_1}"

echo "[3/3] Checking map growth over 10 seconds..."
sleep 10
MAP_DIMS_2="$(get_map_dims || true)"
MAP_STAMP_2="$(get_map_stamp || true)"
if [[ -z "${MAP_DIMS_2}" ]]; then
  echo "FAIL: /map missing on second read"
  exit 1
fi
echo "OK: later map size = ${MAP_DIMS_2}"
echo "OK: later map stamp = ${MAP_STAMP_2}"

if [[ "${MAP_STAMP_1}" == "${MAP_STAMP_2}" ]]; then
  echo "FAIL: /map timestamp did not advance. Mapping is stuck."
  exit 1
fi

if [[ "${MAP_DIMS_1}" == "${MAP_DIMS_2}" ]]; then
  echo "PASS: /map is updating (timestamp changed), dimensions unchanged in this interval."
else
  echo "PASS: map is growing/updating."
fi
