#!/bin/bash
# Copy this project to the Pi and rebuild solo_bridge inside the running `solo` container.
# Usage: bash scripts/deploy_pi.sh <user>@10.42.0.1 [remote_dir]      (default remote_dir: solo_ros)
#        bash scripts/deploy_pi.sh --pis all [--mounted] [remote_dir]
#
# Skips local build products, logs and .env (the Pi keeps its own .env).
# No --delete: files removed here stay on the Pi (runs/ logs are never touched).
set -euo pipefail

here="$(cd "$(dirname "$0")/.." && pwd)"
source "$here/scripts/pi_targets.sh"
if [[ -n ${SWARM_UAV:-} ]]; then
  target=$PI
else
  target="${1:?usage: deploy_pi.sh <user>@<pi-ip> [--mounted] [remote_dir]}"
  shift
fi
mounted=false
if [[ ${1:-} == --mounted ]]; then mounted=true; shift; fi
remote_dir="${1:-solo_ros}"
[[ $# -le 1 && $remote_dir =~ ^[a-zA-Z0-9_./-]+$ ]] || exit 2

rsync -av \
  --exclude 'ros2_ws/build/' --exclude 'ros2_ws/install/' --exclude 'ros2_ws/log/' \
  --exclude 'runs/' --exclude '.env' --exclude '__pycache__/' --exclude '.git/' \
  "$here/" "$target:$remote_dir/"

if $mounted; then
  # Recreate with the new environment and build the current sources into the image.
  ssh "$target" "cd '$remote_dir' && bash -s -- '${SOLO_NAME:-}'" <<'REMOTE'
set -eu
test -f .env || { echo "Configure .env on the Pi first"; exit 1; }
if [[ -n $1 ]] && ! grep -qx "SOLO_NAME=$1" .env; then
  echo "Expected SOLO_NAME=$1 in .env"; exit 1
fi
if grep -q '^AUTOSTART=' .env; then
  sed -i 's/^AUTOSTART=.*/AUTOSTART=sensors,bridge/' .env
else
  printf '\nAUTOSTART=sensors,bridge\n' >> .env
fi
AUTOSTART=sensors,bridge docker compose up -d --build solo
REMOTE
  exit 0
fi

# src/ is bind-mounted into the container, so a colcon build there picks up the new files.
# The result lives in the container only: after `docker compose up -d` recreates it, run this
# again, or `docker compose build` on the Pi to bake the code into the image.
ssh -t "$target" "docker exec solo bash -c 'source /opt/ros/humble/setup.bash && \
  source /ros2_ws/install/setup.bash && cd /ros2_ws && \
  colcon build --symlink-install --packages-select solo_bridge solo_mpc_hardware'" \
  || { echo "!! rebuild failed - is the container running? (cd $remote_dir && docker compose up -d)"; exit 1; }
