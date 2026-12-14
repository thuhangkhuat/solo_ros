#!/bin/bash
# Main process of the `solo` container (started by docker compose at every Pi boot).
# AUTOSTART (from .env): comma-separated list of what to launch, e.g. "sensors,bridge".
#   sensors -> ros2 launch solo_bridge sensors.launch.py   (LD19 + C270 + AprilTag)
#   bridge  -> ros2 launch solo_bridge bridge.launch.py    (Solo serial link; sends velocity only
#                                                           on /$SOLO_NAME/cmd_vel in GUIDED + armed)
#   empty   -> nothing; start nodes by hand with `docker exec -it solo bash`
# Logs: runs/autostart/<item>.log on the Pi (bind mount, kept across restarts).
# The container stays up either way so `docker exec` shells keep working.
source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash
set -m                       # job control: background launches keep normal SIGINT handling

logdir=/ros2_ws/runs/autostart
mkdir -p "$logdir"

# Rebuild the Python packages from the bind-mounted src/ (~2 s, offline). The image's own
# build can be older than src/ and a recreated container loses builds done by hand; this
# keeps entry points and launch files in step with src/ without rebuilding the image.
(cd /ros2_ws && colcon build --symlink-install --packages-select solo_bridge solo_mpc_hardware) \
  > "$logdir/build.log" 2>&1 \
  && echo "autostart: solo_bridge + solo_mpc_hardware built" \
  || echo "autostart: colcon build FAILED - see runs/autostart/build.log (using the previous build)"
source /ros2_ws/install/setup.bash
pids=()
router_pid=
bridge_requested=
IFS=',' read -ra items <<< "${AUTOSTART:-}"
for item in "${items[@]}"; do
  item="$(echo "$item" | tr -d '[:space:]')"
  case "$item" in
    sensors|bridge)
      if [[ "$item" == bridge && -n "$bridge_requested" ]]; then
        continue
      fi
      [[ "$item" == bridge ]] && bridge_requested=1
      if [[ "$item" == bridge && "${BRIDGE_PROTOCOL:-mavlink}" == mavlink ]]; then
        mavlink-routerd -t 0 -e 127.0.0.1:14540 -e "${GCS_IP:-192.168.2.100}:14550" \
          /dev/ttyAMA0:921600 >> "$logdir/mavlink-router.log" 2>&1 &
        router_pid=$!
        sleep 0.3
        if ! kill -0 "$router_pid" 2>/dev/null; then
          echo "autostart: router failed, skipping bridge - see runs/autostart/mavlink-router.log" >&2
          router_pid=
          continue
        fi
        echo "autostart: mavlink-routerd (pid $router_pid)"
      fi
      echo "=== $(date -Is) autostart $item" >> "$logdir/$item.log"
      ros2 launch solo_bridge "$item.launch.py" >> "$logdir/$item.log" 2>&1 &
      pids+=($!)
      echo "autostart: $item (pid $!), log runs/autostart/$item.log"
      ;;
    "") ;;
    *) echo "autostart: unknown item '$item' (use sensors, bridge)" >&2 ;;
  esac
done
[ ${#pids[@]} -eq 0 ] && echo "autostart: nothing to start (AUTOSTART='${AUTOSTART:-}')"

# docker stop -> SIGTERM -> Ctrl+C every launch. The bridge then hovers and switches to LOITER
# if the Solo is GUIDED + armed (see bridge_node shutdown), so give it time to finish.
stop() {
  kill "$idle" 2>/dev/null
  if [ ${#pids[@]} -gt 0 ]; then
    kill -INT "${pids[@]}" 2>/dev/null
    wait "${pids[@]}"          # only the launches, not the idle sleep
  fi
  if [[ -n "$router_pid" ]]; then
    kill -TERM "$router_pid" 2>/dev/null
    wait "$router_pid"
  fi
  exit 0
}
trap stop TERM INT
sleep infinity &
idle=$!
wait "$idle"
