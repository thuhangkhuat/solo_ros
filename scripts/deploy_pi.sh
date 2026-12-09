#!/bin/bash
# Copy this project to the Pi and rebuild solo_bridge inside the running `solo` container.
# Usage: bash scripts/deploy_pi.sh <user>@10.42.0.1 [remote_dir]      (default remote_dir: solo_ros)
#
# Skips local build products, logs and .env (the Pi keeps its own .env).
# No --delete: files removed here stay on the Pi (runs/ logs are never touched).
set -euo pipefail

target="${1:?usage: deploy_pi.sh <user>@<pi-ip> [remote_dir]}"
remote_dir="${2:-solo_ros}"
here="$(cd "$(dirname "$0")/.." && pwd)"

rsync -av \
  --exclude 'ros2_ws/build/' --exclude 'ros2_ws/install/' --exclude 'ros2_ws/log/' \
  --exclude 'runs/' --exclude '.env' --exclude '__pycache__/' --exclude '.git/' \
  "$here/" "$target:$remote_dir/"

# src/ is bind-mounted into the container, so a colcon build there picks up the new files.
# The result lives in the container only: after `docker compose up -d` recreates it, run this
# again, or `docker compose build` on the Pi to bake the code into the image.
ssh -t "$target" "docker exec solo bash -c 'source /opt/ros/humble/setup.bash && \
  source /ros2_ws/install/setup.bash && cd /ros2_ws && \
  colcon build --symlink-install --packages-select solo_bridge solo_mpc_hardware'" \
  || echo "!! rebuild failed - is the container running? (cd $remote_dir && docker compose up -d)"
