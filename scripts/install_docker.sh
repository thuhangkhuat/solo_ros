#!/bin/bash
# Install Docker on the Raspberry Pi (64-bit OS required: uname -m must print aarch64)
set -e
ARCH=$(uname -m)
if [ "$ARCH" != "aarch64" ]; then
  echo "OS is $ARCH. The ros:humble image needs arm64 -> install Raspberry Pi OS 64-bit or Ubuntu 22.04 arm64."
  exit 1
fi
curl -fsSL https://get.docker.com | sudo sh      # installs docker + the docker compose plugin
sudo usermod -aG docker "$USER"
sudo systemctl enable --now docker
docker --version && docker compose version
echo ">> Log out and back in (or reboot) to use docker without sudo."
