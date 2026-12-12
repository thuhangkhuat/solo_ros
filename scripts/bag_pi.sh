#!/bin/bash
# Record camera + LiDAR + flight state on the Pi (rosbag2), copy the bags to the laptop later.
# Recording happens on the Pi, so Wi-Fi drops do not leave gaps in the data.
#
#   bash scripts/bag_pi.sh start [name]   # start recording (name default: <SOLO_NAME>_<date_time>)
#   bash scripts/bag_pi.sh status         # is it recording, bag sizes, free space on the Pi
#   bash scripts/bag_pi.sh stop           # stop cleanly (SIGINT, the bag gets its metadata.yaml)
#   bash scripts/bag_pi.sh fetch [name]   # copy one bag (default: the newest) to ./runs/bags/
#   bash scripts/bag_pi.sh list
#   bash scripts/bag_pi.sh rm <name>      # delete a bag on the Pi (files are root-owned)
#
# Env: PI=pi@10.42.0.1  PI_DIR=solo_ros  SOLO_NAME=solo3  BAG_RAW=1 (also record image_raw)
# Swarm: bash scripts/bag_pi.sh --pis all start [name]  (fetch into runs/bags/soloN/)
# Bags land in ~/solo_ros/runs/bags/ on the Pi (= /ros2_ws/runs/bags in the container).
#
# Size (measured 2026-12-03, indoors): ~2.2 MB per 14 s = ~0.6 GB/hour, mostly the JPEG frames.
# BAG_RAW=1 adds the raw 640x480 image: ~9 MB/s = ~33 GB/hour, the 8 GB free on the SD card lasts ~15 min.
#
# Replay on the laptop:  ros2 bag play runs/bags/<name>      (with view_laptop.sh / rviz2)
# Read in Python:        rosbag2_py.SequentialReader (use /usr/bin/python3, not anaconda)
set -euo pipefail

here="$(cd "$(dirname "$0")/.." && pwd)"
source "$here/scripts/pi_targets.sh"
pi="${PI:-pi@10.42.0.1}"
pi_dir="${PI_DIR:-solo_ros}"
v="${SOLO_NAME:-solo3}"
dest="$here/runs/bags"
if [[ -n ${SWARM_UAV:-} ]]; then dest="$dest/$v"; fi
[[ $v =~ ^[A-Za-z_][A-Za-z0-9_]*$ && $pi_dir =~ ^[A-Za-z0-9_./-]+$ ]] || exit 2
valid_name() { [[ $1 =~ ^[A-Za-z0-9_][A-Za-z0-9_.-]*$ ]] || { echo "Invalid bag name" >&2; exit 2; }; }
if [[ -n ${2:-} ]]; then valid_name "$2"; fi
bags_host="$pi_dir/runs/bags"          # on the Pi
bags_ctr=/ros2_ws/runs/bags            # inside the container
ros_env='source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash'

topics=(
  /$v/scan
  /$v/camera/image_raw/compressed
  /$v/camera/camera_info
  /$v/camera/detections
  /tf /tf_static
  /$v/global_position /$v/rel_alt /$v/velocity /$v/heading_deg
  /$v/mode /$v/armed /$v/link_ok /$v/cmd_vel
)
[ "${BAG_RAW:-0}" = 1 ] && topics+=(/$v/camera/image_raw)
if [[ -n ${SWARM_UAV:-} ]]; then
  topics+=(/$v/battery_voltage /$v/gps_satellites /swarm/origin /swarm/mission_cmd
           /$SWARM_UAV/mpc/{pose,link_status,status,target_status,shared_plan})
fi

pi_sh() { ssh "$pi" "$@"; }
recording() { pi_running 'ros2 bag record'; }

case "${1:-}" in
  start)
    if recording; then echo "already recording (bag_pi.sh stop first)"; exit 1; fi
    name="${2:-${v}_$(date +%Y%m%d_%H%M%S)}"
    pi_sh "mkdir -p $bags_host && test ! -e $bags_host/$name" \
      || { echo "bag $name already exists on the Pi"; exit 1; }
    # -d: runs detached in the container, keeps going if this laptop disconnects
    pi_sh "docker exec -d solo bash -c '$ros_env && exec ros2 bag record \
      -o $bags_ctr/$name ${topics[*]} > $bags_ctr/$name.log 2>&1'"
    sleep 3
    if recording; then
      echo "recording -> Pi:~/$bags_host/$name   (log: $name.log)"
      echo "topics: ${topics[*]}"
    else
      echo "!! recorder did not start:"; pi_sh "cat $bags_host/$name.log"; exit 1
    fi
    ;;
  stop)
    recording || { echo "not recording"; exit 0; }
    pi_sh "docker exec solo pkill -INT -f 'ros2 bag record'"
    for _ in $(seq 20); do recording || break; sleep 0.5; done
    if recording; then echo "!! still running"; exit 1; fi
    echo "stopped"
    pi_sh "cd $bags_host && ls -td */ | head -1 | xargs du -sh"
    ;;
  status)
    recording && echo "RECORDING" || echo "not recording"
    pi_sh "cd $bags_host 2>/dev/null && du -sh */ 2>/dev/null | tail -5; df -h ~ | tail -1"
    ;;
  list)
    pi_sh "if cd $bags_host 2>/dev/null && compgen -G '*/' >/dev/null; then du -sh */; else echo 'no bags yet'; fi"
    ;;
  fetch)
    name="${2:-$(pi_sh "cd $bags_host && ls -td */ | head -1" | tr -d '/\n')}"
    [ -n "$name" ] || { echo "no bag on the Pi"; exit 1; }
    valid_name "$name"
    if [ "$name" = "$(pi_sh "cd $bags_host && ls -td */ | head -1" | tr -d '/\n')" ] && recording; then
      echo "!! $name is still being recorded: bag_pi.sh stop first"; exit 1
    fi
    size=$(pi_sh "du -sm $bags_host/$name" | cut -f1)
    free=$(df -m --output=avail "$here" | tail -1)
    echo "$name: ${size} MB, laptop free: ${free} MB"
    [ "$size" -lt $((free - 1024)) ] || { echo "!! not enough space on the laptop (keeps 1 GB free)"; exit 1; }
    mkdir -p "$dest"
    rsync -a --info=progress2 "$pi:$bags_host/$name" "$pi:$bags_host/$name.log" "$dest/"
    echo "-> $dest/$name"
    ;;
  rm)
    name="${2:?usage: bag_pi.sh rm <name>}"
    pi_sh "docker exec solo rm -rf $bags_ctr/$name $bags_ctr/$name.log" && echo "deleted $name"
    ;;
  *)
    sed -n '2,19p' "$0"; exit 1
    ;;
esac
