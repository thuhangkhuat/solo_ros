#!/bin/bash
# Start / stop an MPC test on the Pi, from the laptop: controller + solo_link + setpoint (default)
# or + target_observer (track: follow the AprilTag robot at 2.5 m; track2m: at 2.0 m).
#
#   bash scripts/mpc_pi.sh start [setpoint|track|track2m]   # Solo ON THE GROUND, disarmed, nose = "forward"
#   bash scripts/mpc_pi.sh status [uav_name]    # origin latched? MPC reason, goal distance / tag seen
#   bash scripts/mpc_pi.sh log       # follow the launch log (Ctrl+C to leave; MPC keeps running)
#   bash scripts/mpc_pi.sh stop
#
# Env: PI=pi@10.42.0.1
# Swarm: bash scripts/mpc_pi.sh --pis all start [setpoint|track]  (start swarm_origin separately)
# Logs: Pi ~/solo_ros/runs/mpc/<date_time>/ (mpc.jsonl, solo_link.jsonl) + <date_time>.log
# The first start compiles the planner (numba, cached afterwards): wait for "initialized".
set -euo pipefail

source "$(dirname "$0")/pi_targets.sh"
pi="${PI:-pi@10.42.0.1}"
ros_env='source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash'
pattern='ros2 launch (solo_bridge mpc_(setpoint|track)|solo_mpc_hardware solo)\.launch\.py'
running() { pi_running "$pattern"; }
swarm=${SWARM_UAV:-}

case "${1:-}" in
  start)
    if running; then echo "already running (mpc_pi.sh stop first)"; exit 1; fi
    test="${2:-setpoint}"
    package=solo_bridge
    launch="mpc_$test.launch.py"; args=""
    if [[ -n $swarm ]]; then
      cfg=/ros2_ws/install/solo_mpc_hardware/share/solo_mpc_hardware/config
      fleet=${SWARM_FLEET:-$cfg/swarm_fleet.yaml}
      field=${SWARM_FIELD:-$cfg/swarm_field.yaml}
      case "$test" in
        setpoint) package=solo_mpc_hardware; launch=solo.launch.py; settings=$cfg/swarm_setpoint.yaml ;;
        track) settings=/ros2_ws/install/solo_bridge/share/solo_bridge/config/swarm_track.yaml ;;
        *) echo "Swarm supports setpoint or track"; exit 2 ;;
      esac
      settings=${SWARM_SETTINGS:-$settings}
      for path in "$fleet" "$field" "$settings"; do
        [[ $path =~ ^/[a-zA-Z0-9_./-]+$ ]] || { echo "Invalid config path"; exit 2; }
      done
      args="fleet:=$fleet scenario:=$field settings:=$settings uav_name:=$swarm"
      ssh "$pi" "docker exec solo printenv SOLO_NAME" | grep -Fxq "$SOLO_NAME" ||
        { echo "Expected SOLO_NAME=$SOLO_NAME in container"; exit 1; }
    else
      case "$test" in
        setpoint) ready="take off by RC to 1.0-3.5 m (MPC holds the altitude at m), G, then in teleop: p (goal), m (MPC)" ;;
        track)    ready="take off by RC to ~2.5 m (MPC holds the altitude at m), over the robot until teleop shows TAG, G, m" ;;
        track2m)  ready="take off by RC to ~2.0 m (MPC holds the altitude at m), over the robot until teleop shows TAG, G, m"
                  launch=mpc_track.launch.py; cfg=/ros2_ws/install/solo_bridge/share/solo_bridge/config
                  args="settings:=$cfg/mpc_track_2m.yaml scenario:=$cfg/mpc_field_track_2m.yaml" ;;
        *) echo "unknown test '$test' (setpoint|track|track2m)"; exit 1 ;;
      esac
    fi
    armed=$(ssh "$pi" "docker exec solo bash -c '$ros_env && timeout 8 ros2 topic echo --no-daemon --once /\${SOLO_NAME:-solo3}/armed --field data 2>/dev/null | head -1'")
    if [[ -n $swarm && ${armed,,} != false ]]; then
      echo "Cannot confirm DISARM for $SOLO_NAME"; exit 1
    fi
    if [ "${armed,,}" = "true" ]; then
      echo "!! the Solo is armed: the world origin must latch on the ground. Land and disarm first."; exit 1
    fi
    name=$(date +%Y%m%d_%H%M%S)
    ssh "$pi" "mkdir -p solo_ros/runs/mpc && docker exec -d solo bash -c 'ulimit -c 0 && $ros_env && exec ros2 launch \
      $package $launch $args run_dir:=/ros2_ws/runs/mpc/$name > /ros2_ws/runs/mpc/$name.log 2>&1'"
    echo "started $test -> Pi:~/solo_ros/runs/mpc/$name (log: $name.log)"
    if [[ -n $swarm ]]; then
      # Origin consensus requires the other launches to be running too.
      sleep 2
      running || { echo "Launch exited, check log"; exit 1; }
      echo "$swarm: verify shared origin_id and origin_ready in swarm_commander"
      exit 0
    fi
    echo "waiting for the world origin (keep the Solo still, disarmed) ..."
    for _ in $(seq 60); do
      sleep 2
      if ssh "$pi" "grep -q 'world origin latched' solo_ros/runs/mpc/$name.log"; then
        ssh "$pi" "grep -a 'world origin latched' solo_ros/runs/mpc/$name.log | sed 's/\x1b\[[0-9;]*m//g' | tail -1"
        echo "ready: $ready"; exit 0
      fi
      ssh "$pi" "grep -aiE -m5 'error|traceback' solo_ros/runs/mpc/$name.log" && { echo "!! see: mpc_pi.sh log"; exit 1; }
    done
    echo "!! no origin after 120 s (GPS fix? heading?) - check: mpc_pi.sh log"
    ;;
  stop)
    running || { echo "not running"; exit 0; }
    ssh "$pi" "docker exec solo pkill -INT -f '$pattern'"
    for _ in $(seq 20); do running || break; sleep 0.5; done
    if running; then echo "!! still running"; exit 1; fi
    echo "stopped"
    ;;
  status)
    prefix=/mpc
    if [[ -n $swarm ]]; then
      [[ $# == 1 ]] || { echo "--pis selects the UAV name"; exit 2; }
      prefix="/$swarm/mpc"
    elif [[ -n "${2:-}" ]]; then
      [[ "$2" =~ ^[a-zA-Z_][a-zA-Z0-9_]*$ ]] || { echo "invalid uav_name" >&2; exit 1; }
      prefix="/$2/mpc"
    fi
    if [[ "$prefix" == /mpc ]]; then
      running && echo "RUNNING" || { echo "not running"; exit 0; }
    fi
    ssh "$pi" "docker exec solo bash -c '$ros_env || exit 1
      topics=(link_status)
      if [[ $prefix != /mpc ]]; then topics+=(status); fi
      if pgrep -f [m]pc_track.launch.py >/dev/null; then topics+=(target_status)
      elif [[ $prefix == /mpc ]]; then topics+=(setpoint_status); fi
      for topic in \"\${topics[@]}\"; do
        timeout 8 ros2 topic echo --no-daemon --once $prefix/\$topic --field data 2>/dev/null | head -1
      done'"
    ;;
  log)
    follow=-f
    if [[ -n $swarm ]]; then follow=""; fi
    ssh -t "$pi" "tail -n 40 $follow \$(ls -t solo_ros/runs/mpc/*.log | head -1)"
    ;;
  *)
    sed -n '2,12p' "$0"; exit 1
    ;;
esac
