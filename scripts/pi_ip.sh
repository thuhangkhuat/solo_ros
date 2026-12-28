#!/bin/bash
# Print the address of this Solo's Pi, for the other laptop scripts.
#   bash scripts/pi_ip.sh                  # solo3 -> 192.168.2.103 if it answers, else 10.42.0.1
#   SOLO_NAME=solo1 bash scripts/pi_ip.sh  # solo1 -> 192.168.2.101 ...
#   PI_IP=10.42.0.1 bash scripts/...       # force one address
#
# Network: every Pi joins the SOLO_SWARM_5G router (no internet) with a static
# 192.168.2.10<N> for solo<N>; when it cannot find the router at boot it falls back to its
# own hotspot (SSID 3dr_<N>, Pi = 10.42.0.1). The laptop joins the router on its internal
# Wi-Fi (wlo1, 192.168.2.100) and the internet on the USB Wi-Fi.
if [ -n "${PI_IP:-}" ]; then echo "$PI_IP"; exit 0; fi
n="${SOLO_NAME:-solo3}"; n="${n#solo}"
for ip in "192.168.2.10${n}" 10.42.0.1; do
  if ping -c1 -W1 "$ip" >/dev/null 2>&1; then echo "$ip"; exit 0; fi
done
echo 10.42.0.1      # nothing answered: the caller's ssh / ROS error tells the user
