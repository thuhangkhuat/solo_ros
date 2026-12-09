#!/bin/bash
set -e
# Write the Fast DDS discovery profile once at container start; `docker exec` shells
# inherit FASTRTPS_DEFAULT_PROFILES_FILE from the container and read the same file.
if [ -n "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" ]; then
  fastdds_profile.sh "${ROS_PEERS:-}" > "$FASTRTPS_DEFAULT_PROFILES_FILE"
fi
source /opt/ros/humble/setup.bash
if [ -f /ros2_ws/install/setup.bash ]; then
  source /ros2_ws/install/setup.bash
fi
exec "$@"
