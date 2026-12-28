#!/bin/bash
# RViz on the laptop: LiDAR scan, camera image and TF from the Pi.
# Usage: bash scripts/view_laptop.sh [pi_ip]
#        SOLO_NAME=solo1 bash scripts/view_laptop.sh <pi_ip>     (another Solo; default solo3)
#
# The raw 640x480 RGB image is ~27 MB/s at 30 Hz, too much for Wi-Fi. Only the JPEG
# stream (/<SOLO_NAME>/camera/image_raw/compressed, ~250 KB/s) and the detections cross the
# network; tag_overlay.py decompresses and rectifies it here and draws the AprilTag outlines
# and ids (banner: TAG ids=... / TAG -) into /<SOLO_NAME>/camera/image_laptop for RViz.
set -eo pipefail
dir="$(cd "$(dirname "$0")/.." && pwd)"
source "$dir/scripts/laptop_ros.sh" "${1:-$(bash "$dir/scripts/pi_ip.sh")}"
[ -n "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" ] || exit 1
v="${SOLO_NAME:-solo3}"

# JPEG -> rectified image with the tag outlines and ids drawn (scripts/tag_overlay.py)
/usr/bin/python3 "$dir/scripts/tag_overlay.py" "$v" &
republish=$!
cfg="$(mktemp --suffix .rviz)"
sed "s|SOLO_NAME|$v|g" "$dir/rviz/laptop.rviz" > "$cfg"
trap 'kill $republish 2>/dev/null; rm -f "$cfg"' EXIT

rviz2 -d "$cfg"
