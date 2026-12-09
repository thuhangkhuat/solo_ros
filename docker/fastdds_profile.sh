#!/bin/bash
# Print a Fast DDS profile that keeps the normal discovery (LAN multicast + same host)
# and adds unicast peers, for networks that drop multicast (Tailscale, campus Wi-Fi).
# Usage: fastdds_profile.sh "100.122.236.5,100.64.0.7" > fastdds_peers.xml
# Used by the container entrypoint (from $ROS_PEERS) and on the laptop by hand.
set -euo pipefail

peers="${1:-}"
locators=""
IFS=',' read -ra list <<< "$peers"
for ip in "${list[@]}"; do
  ip="$(echo "$ip" | tr -d '[:space:]')"
  [ -z "$ip" ] && continue
  if ! [[ "$ip" =~ ^([0-9]{1,3}\.){3}[0-9]{1,3}$ ]]; then
    echo "fastdds_profile.sh: '$ip' is not an IPv4 address" >&2
    exit 1
  fi
  locators+="          <locator><udpv4><address>${ip}</address></udpv4></locator>"$'\n'
done

cat <<XML
<?xml version="1.0" encoding="UTF-8"?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profile">
  <participant profile_name="solo_discovery" is_default_profile="true">
    <rtps>
      <builtin>
        <initialPeersList>
          <!-- default discovery: LAN multicast and processes on this host -->
          <locator><udpv4><address>239.255.0.1</address></udpv4></locator>
          <locator><udpv4><address>127.0.0.1</address></udpv4></locator>
          <!-- unicast peers from ROS_PEERS -->
${locators}        </initialPeersList>
      </builtin>
    </rtps>
  </participant>
</profiles>
XML
