#!/bin/bash
# Keyboard teleop on the laptop; the Pi runs solo_bridge (topics + services).
# Usage: bash scripts/teleop_laptop.sh [pi_ip] [--ros-args -p max_xy:=0.5 ...]
#        SOLO_NAME=solo1 bash scripts/teleop_laptop.sh     (another Solo; default solo3)
#
# First time (or after changing solo_interfaces / solo_bridge), build on the laptop:
#   bash scripts/teleop_laptop.sh --build
#
# Velocity goes out as /<SOLO_NAME>/cmd_vel at 10 Hz over Wi-Fi; if the link drops for 0.5 s the
# bridge on the Pi sends hover. Mode / arm / takeoff are service calls to the bridge.
set -eo pipefail
dir="$(cd "$(dirname "$0")/.." && pwd)"

# ROS Humble needs the system Python 3.10, not anaconda's python3
PATH="$(echo "$PATH" | tr ':' '\n' | grep -v anaconda | paste -sd:)"
unset CONDA_PREFIX CONDA_DEFAULT_ENV PYTHONPATH
export PATH

pi_ip="$(bash "$dir/scripts/pi_ip.sh")"   # router 192.168.2.10N, else hotspot 10.42.0.1
if [[ "${1:-}" =~ ^[0-9.]+$ ]]; then pi_ip="$1"; shift; fi

export SOLO_NAME="${SOLO_NAME:-solo3}"
source /opt/ros/humble/setup.bash
if [ "${1:-}" = "--build" ]; then
  cd "$dir/ros2_ws"
  colcon build --symlink-install --packages-select solo_interfaces solo_bridge \
    --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
  exit 0
fi

source "$dir/scripts/laptop_ros.sh" "$pi_ip"
[ -n "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" ] || exit 1
source "$dir/ros2_ws/install/setup.bash"

if ! ros2 service list --no-daemon --spin-time 5 2>/dev/null | grep -q "^/$SOLO_NAME/arm\$"; then
  echo "!! /$SOLO_NAME/arm not visible - is the bridge running on the Pi (AUTOSTART=...bridge)?"
fi
exec ros2 run solo_bridge teleop_key "$@"
