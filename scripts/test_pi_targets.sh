#!/bin/bash
# Offline integration checks. No network, Docker daemon or ROS installation needed.
set -euo pipefail
cd "$(dirname "$0")/.."
export sandbox
sandbox=$(mktemp -d)
trap 'rm -rf "$sandbox"' EXIT
unset PI_USER SWARM_UAV SWARM_SETTINGS SWARM_FIELD SWARM_FLEET
sleep() { :; }
rsync() { echo "$*" >> "$sandbox/calls"; }
docker() { echo "$AUTOSTART $*" >> "$sandbox/calls"; }
ssh() {
  echo "$*" >> "$sandbox/calls"
  [[ $1 != "${offline:-}" ]] || return 255
  case "$*" in
    *"bash -s --"*) (cd "$sandbox/$SOLO_NAME" && bash -s -- "$SOLO_NAME") ;;
    *"printenv SOLO_NAME"*) echo "$SOLO_NAME" ;;
    *"topic echo"*"/armed"*) echo "${armed_state:-False}" ;;
    *"ls -td"*) echo "bench/" ;;
    *"du -sm"*) echo 2 ;;
    *"pgrep"*) test -f "$sandbox/$SOLO_NAME/running" ;;
    *"exec ros2 launch"*|*"exec ros2 bag record"*) touch "$sandbox/$SOLO_NAME/running" ;;
  esac
}
export -f ssh rsync docker sleep
for i in 1 2 3; do
  mkdir "$sandbox/solo$i"
  printf 'SOLO_NAME=solo%s\nAUTOSTART=\nROS_DOMAIN_ID=0\n' "$i" > "$sandbox/solo$i/.env"
done
bash scripts/deploy_pi.sh --pis all --mounted
for i in 1 2 3; do
  grep -qx 'AUTOSTART=sensors,bridge' "$sandbox/solo$i/.env"
  grep -qx 'ROS_DOMAIN_ID=0' "$sandbox/solo$i/.env"
  grep -Fq "pi@192.168.2.10$i:solo_ros/" "$sandbox/calls"
done
[[ $(grep -c 'sensors,bridge compose up -d --build solo' "$sandbox/calls") == 3 ]]
pair=192.168.2.102,192.168.2.101
bash scripts/mpc_pi.sh --pis "$pair" start setpoint
grep -q '102 .*solo_mpc_hardware solo.launch.py .*uav_name:=uav2' "$sandbox/calls"
grep -q '101 .*uav_name:=uav1' "$sandbox/calls"
if armed_state=True bash scripts/mpc_pi.sh --pis 192.168.2.103 start track; then exit 1; fi
[[ ! -f $sandbox/solo3/running ]]
bash scripts/mpc_pi.sh --pis 192.168.2.103 start track
grep -q '103 .*mpc_track.launch.py .*swarm_track.yaml uav_name:=uav3' "$sandbox/calls"
rm "$sandbox"/solo*/running
bash scripts/bag_pi.sh --pis all start bench
for i in 1 2 3; do
  grep -q "10$i .*bag record .* /solo$i/scan .* /uav$i/mpc/pose" "$sandbox/calls"
done
> "$sandbox/calls"
if bash scripts/bag_pi.sh --pis "$pair,192.168.2.102" rm bench; then exit 1; fi
if bash scripts/bag_pi.sh --pis all rm ../bad; then exit 1; fi
[[ ! -s $sandbox/calls ]]
if offline=pi@192.168.2.102 bash scripts/bag_pi.sh --pis all status; then exit 1; fi
grep -q '103 .*pgrep' "$sandbox/calls"
rm "$sandbox"/solo*/running
mkdir -p "$sandbox/repo/scripts"
cp scripts/{bag_pi,pi_targets}.sh "$sandbox/repo/scripts/"
df() { echo 5000; }
export -f df
bash "$sandbox/repo/scripts/bag_pi.sh" --pis all fetch bench
for i in 1 2 3; do
  grep -q "10$i:solo_ros/runs/bags/bench.log .*runs/bags/solo$i/" "$sandbox/calls"
done
echo "Pi tests passed"
