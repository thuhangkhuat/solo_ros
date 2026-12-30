#!/bin/bash
# Start / stop an MPC test on the Pi, from the laptop: controller + solo_link + setpoint (default)
# or + target_observer (track: follow the AprilTag robot at ~3.3 m, MPC with the
# Solo's velocity loop in its model).
#
#   bash scripts/mpc_pi.sh start [setpoint|track]   # Solo ON THE GROUND, disarmed, nose = "forward"
#   bash scripts/mpc_pi.sh start track nolidar   # LD19 out: empty scans, NO obstacle avoidance (clear field)
#   bash scripts/mpc_pi.sh start track virtual 3,-0.85 6,0.85,0.2   # virtual poles, "forward,right[,radius]" in m
#                                    # from the drone when m is pressed (forward = its nose then). LD19 ignored: clear field
#   bash scripts/mpc_pi.sh start track fast [nolidar | virtual ...]   # robot up to 0.7 m/s, drone up to 1.0 m/s
#   bash scripts/mpc_pi.sh status    # origin latched? MPC reason, goal distance / tag seen
#   bash scripts/mpc_pi.sh log       # follow the launch log (Ctrl+C to leave; MPC keeps running)
#   bash scripts/mpc_pi.sh stop
#
# Env: PI=pi@<ip> (default: scripts/pi_ip.sh, router 192.168.2.10N or hotspot 10.42.0.1)
# Logs: Pi ~/solo_ros/runs/mpc/<date_time>/ (mpc.jsonl, solo_link.jsonl) + <date_time>.log
# The first start compiles the planner (numba, cached afterwards): wait for "initialized".
set -euo pipefail

pi="${PI:-pi@$(bash "$(dirname "$0")/pi_ip.sh")}"
ros_env='source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash'
running() { ssh "$pi" "docker exec solo pgrep -f 'mpc_(setpoint|track).launch.py'" >/dev/null 2>&1; }

case "${1:-}" in
  start)
    if running; then echo "already running (mpc_pi.sh stop first)"; exit 1; fi
    test="${2:-setpoint}"
    launch="mpc_$test.launch.py"; args=""
    case "$test" in
      setpoint) ready="take off by RC to 1.0-3.5 m (MPC holds the altitude at m), G, then in teleop: p (goal), m (MPC)" ;;
      track)    ready="take off by RC to ~3.3 m (MPC holds the altitude at m), over the robot until teleop shows TAG, G, m"
                echo "!! track: obstacle avoidance NOT tested with this MPC - clear field only" ;;
      *) echo "unknown test '$test' (setpoint|track)"; exit 1 ;;
    esac
    shift $(( $# < 2 ? $# : 2 ))   # what is left: [fast] [nolidar | virtual poles...]
    [ $# -eq 0 ] || [ "$test" = "track" ] || { echo "$1: only for track"; exit 1; }
    if [ "${1:-}" = "fast" ]; then
      shift
      args="$args settings:=/ros2_ws/install/solo_bridge/share/solo_bridge/config/mpc_track_fast.yaml"
      echo "!! fast: the drone may fly 1.0 m/s. Not flown yet: ~20 s over the parked robot first, growing swing = take over by RC"
    fi
    case "${1:-}" in
      ""|virtual) ;;
      nolidar) [ $# -eq 1 ] || { echo "unexpected after nolidar: ${*:2}"; exit 1; } ;;
      *) echo "unknown option '$1' (order: [fast] [nolidar | virtual poles...])"; exit 1 ;;
    esac
    if [ "${1:-}" = "nolidar" ]; then
      args="$args no_lidar:=true"
      echo "!! nolidar: the LD19 is ignored, MPC avoids NOTHING - clear field only"
    fi
    if [ "${1:-}" = "virtual" ]; then
      poles="$(IFS=/; echo "${*:2}")"
      [[ "$poles" =~ ^[-0-9.,/]+$ ]] || { echo 'virtual: give poles as "forward,right[,radius]", e.g. virtual 3,-0.85'; exit 1; }
      args="$args virtual_obstacles:=$poles"
      echo "!! virtual poles: $poles (from the drone when m is pressed, forward = its nose then). The LD19 is ignored, NOTHING real is avoided - clear field only"
    fi
    armed=$(ssh "$pi" "docker exec solo bash -c '$ros_env && timeout 8 ros2 topic echo --no-daemon --once /\${SOLO_NAME:-solo3}/armed --field data 2>/dev/null | head -1'" || true)
    if [ "$armed" = "True" ]; then
      echo "!! the Solo is armed: the world origin must latch on the ground. Land and disarm first."; exit 1
    fi
    name=$(date +%Y%m%d_%H%M%S)
    ssh "$pi" "mkdir -p solo_ros/runs/mpc && docker exec -d solo bash -c 'ulimit -c 0 && $ros_env && exec ros2 launch \
      solo_bridge $launch $args run_dir:=/ros2_ws/runs/mpc/$name > /ros2_ws/runs/mpc/$name.log 2>&1'"
    echo "started $test -> Pi:~/solo_ros/runs/mpc/$name (log: $name.log)"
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
    ssh "$pi" "docker exec solo pkill -INT -f 'mpc_(setpoint|track).launch.py'"
    for _ in $(seq 20); do running || break; sleep 0.5; done
    running && echo "!! still running" || echo "stopped"
    ;;
  status)
    running && echo "RUNNING" || { echo "not running"; exit 0; }
    ssh "$pi" "docker exec solo bash -c '$ros_env && timeout 8 ros2 topic echo --no-daemon --once /mpc/link_status --field data 2>/dev/null | head -1; if pgrep -f [m]pc_track.launch.py >/dev/null; then t=/mpc/target_status; else t=/mpc/setpoint_status; fi; timeout 8 ros2 topic echo --no-daemon --once \$t --field data 2>/dev/null | head -1'"
    ;;
  log)
    ssh -t "$pi" "tail -n 40 -f \$(ls -t solo_ros/runs/mpc/*.log | head -1)"
    ;;
  *)
    sed -n '2,16p' "$0"; exit 1
    ;;
esac
