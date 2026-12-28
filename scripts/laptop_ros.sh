# ROS 2 environment for a laptop on the Pi's Wi-Fi. SOURCE it, do not run it:
#   source scripts/laptop_ros.sh              # Pi from scripts/pi_ip.sh (router 192.168.2.10N, else hotspot 10.42.0.1)
#   source scripts/laptop_ros.sh 100.122.236.5   # or the Pi's Tailscale IP
#
# Writes a Fast DDS profile with unicast peers (this laptop + the Pi) next to the normal
# multicast discovery, so topics show up even on a laptop with several networks
# (campus Wi-Fi, Tailscale, the Pi hotspot).

_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
_pi_ip="${1:-$(bash "$_dir/scripts/pi_ip.sh")}"
_my_ip="$(ip -4 route get "$_pi_ip" 2>/dev/null | grep -oP 'src \K[\d.]+')"

if [ -z "$_my_ip" ]; then
  echo "laptop_ros.sh: no route to $_pi_ip - connected to the Pi Wi-Fi?"
else
  source /opt/ros/humble/setup.bash
  bash "$_dir/docker/fastdds_profile.sh" "$_pi_ip,$_my_ip" > "$HOME/.fastdds_solo.xml"
  export FASTRTPS_DEFAULT_PROFILES_FILE="$HOME/.fastdds_solo.xml"
  export ROS_DOMAIN_ID=0                    # must match ROS_DOMAIN_ID in the Pi's .env
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  unset ROS_LOCALHOST_ONLY
  ros2 daemon stop >/dev/null 2>&1          # the daemon caches discovery; restart it
  echo "ROS 2 ready: laptop $_my_ip <-> Pi $_pi_ip (domain $ROS_DOMAIN_ID)"
  echo "Put ROS_PEERS=$_pi_ip,$_my_ip in the Pi's .env (then docker compose up -d there)"
fi
unset _pi_ip _my_ip _dir
