#!/bin/bash
# RViz on the laptop: LiDAR scan, camera image and TF from the Pi.
# Swarm: bash scripts/view_laptop.sh --swarm
# Usage: bash scripts/view_laptop.sh [pi_ip]
#        SOLO_NAME=solo1 bash scripts/view_laptop.sh <pi_ip>     (another Solo; default solo3)
#
# The raw 640x480 RGB image is ~27 MB/s at 30 Hz, too much for Wi-Fi. Only the JPEG
# stream (/<SOLO_NAME>/camera/image_raw/compressed, ~250 KB/s) crosses the network; it is
# decompressed here to /<SOLO_NAME>/camera/image_laptop for RViz.
set -eo pipefail
dir="$(cd "$(dirname "$0")/.." && pwd)"
if [[ ${1:-} == --swarm ]]; then
  source "$dir/scripts/pi_targets.sh"
  peers=$swarm_ips
  vehicles=(solo1 solo2 solo3)
  cfg="$dir/rviz/laptop.rviz"
else
  peers=${1:-10.42.0.1}
  vehicles=("${SOLO_NAME:-solo3}")
  [[ ${vehicles[0]} =~ ^[a-zA-Z_][a-zA-Z0-9_]*$ ]] || exit 2
fi
source "$dir/scripts/laptop_ros.sh" "$peers"
[ -n "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" ] || exit 1

pids=()
cleanup() {
  for pid in "${pids[@]}"; do kill "$pid" 2>/dev/null || true; done
  if [[ -n ${single_cfg:-} ]]; then rm -f "$single_cfg"; fi
}
single_cfg=""
trap cleanup EXIT
if (( ${#vehicles[@]} == 1 )); then
  single_cfg="$(mktemp --suffix .rviz)"
  cfg=$single_cfg
  sed "s|SOLO_NAME|${vehicles[0]}|g" "$dir/rviz/single.rviz" > "$cfg"
fi
for v in "${vehicles[@]}"; do
  /opt/ros/humble/lib/image_transport/republish compressed raw --ros-args \
    -r __node:="${v}_republish" -r in/compressed:="/$v/camera/image_raw/compressed" \
    -r out:="/$v/camera/image_laptop" &
  pids+=("$!")
done
rviz2 -d "$cfg"
