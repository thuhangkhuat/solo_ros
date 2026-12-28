#!/bin/bash
# Set the C270 exposure on the Pi while it runs (watch the effect in view_laptop.sh).
# Usage: bash scripts/camera_exposure.sh <exposure> [gain] [pi_ip]
#   exposure: 0 = auto, N > 0 = manual N x 0.1 ms (sunlight ~10-50, shade 50-200)
#   gain:     0-255 (optional; -1 = leave)
#   SOLO_NAME=solo1 bash scripts/camera_exposure.sh 30      (another Solo; default solo3)
# Not kept across a restart of the sensors: put the value that works in
# ros2_ws/src/solo_bridge/config/camera.yaml, then deploy.
set -eo pipefail
exposure="${1:?usage: camera_exposure.sh <exposure: 0 auto | N x 0.1 ms> [gain] [pi_ip]}"
gain="${2:--1}"
dir="$(cd "$(dirname "$0")/.." && pwd)"
source "$dir/scripts/laptop_ros.sh" "${3:-$(bash "$dir/scripts/pi_ip.sh")}" > /dev/null
[ -n "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" ] || exit 1
node="/${SOLO_NAME:-solo3}/camera/c270_camera"
ros2 param set --no-daemon "$node" exposure "$exposure"
[ "$gain" = "-1" ] || ros2 param set --no-daemon "$node" gain "$gain"
