#!/bin/bash
# Replay a recorded bag in RViz on the laptop (scan, camera, TF), looping.
# Usage: bash scripts/play_bag.sh runs/bags/<name> [rate]       e.g. ... runs/bags/test1 0.5
#        SOLO_NAME=solo1 bash scripts/play_bag.sh <bag>          (bag of another Solo; default solo3)
#
# Runs on a private ROS domain, localhost only, so the replay never mixes with
# (or sends cmd_vel to) a live Pi on the same Wi-Fi.
set -eo pipefail
bag="${1:?usage: play_bag.sh <bag_dir> [rate]}"
rate="${2:-1.0}"
v="${SOLO_NAME:-solo3}"
dir="$(cd "$(dirname "$0")/.." && pwd)"

export PATH="$(echo "$PATH" | tr : '\n' | grep -v anaconda | paste -sd:)"
unset FASTRTPS_DEFAULT_PROFILES_FILE
export ROS_DOMAIN_ID=88 ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash

# /tf_static must be latched or RViz misses it (a reindexed bag loses the recorded QoS)
qos="$(mktemp --suffix .yaml)"
cat > "$qos" <<EOF
/tf_static:
  history: keep_all
  durability: transient_local
  reliability: reliable
EOF
cfg="$(mktemp --suffix .rviz)"
sed "s|SOLO_NAME|$v|g" "$dir/rviz/single.rviz" > "$cfg"

# Play every topic except cmd_vel
topics=$(ros2 bag info "$bag" | grep -o 'Topic: [^ ]*' | awk '{print $2}' | grep -v '/cmd_vel$')
ros2 bag play "$bag" --loop --clock -r "$rate" --topics $topics \
  --qos-profile-overrides-path "$qos" &
play=$!
/opt/ros/humble/lib/image_transport/republish compressed raw --ros-args -p use_sim_time:=true \
  -r in/compressed:=/$v/camera/image_raw/compressed -r out:=/$v/camera/image_laptop &
republish=$!
trap 'kill $play $republish 2>/dev/null; rm -f "$qos" "$cfg"' EXIT

rviz2 -d "$cfg" --ros-args -p use_sim_time:=true
