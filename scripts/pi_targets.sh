# Source before parsing the legacy single-Pi arguments. Run each target in
# a fresh shell so set -e remains effective even when another Pi fails.
swarm_ips=192.168.2.101,192.168.2.102,192.168.2.103
if [[ ${1:-} == --pis ]]; then
  list=${2:?usage: --pis all|192.168.2.101,192.168.2.102}
  shift 2
  [[ $list != all ]] || list=$swarm_ips
  [[ $list =~ ^192\.168\.2\.10[123](,192\.168\.2\.10[123])*$ ]] ||
    { echo "Invalid Pi list: $list" >&2; exit 2; }
  IFS=, read -ra targets <<< "$list"
  declare -A seen=()
  for ip in "${targets[@]}"; do
    [[ ! ${seen[$ip]+present} ]] || { echo "Duplicate Pi: $ip" >&2; exit 2; }
    seen[$ip]=1
  done
  failed=0
  for ip in "${targets[@]}"; do
    echo "=== solo${ip: -1} ($ip) ==="
    PI="${PI_USER:-pi}@$ip" SOLO_NAME="solo${ip: -1}" SWARM_UAV="uav${ip: -1}" \
      bash "$0" "$@" || { echo "Failed: $ip" >&2; failed=1; }
  done
  exit "$failed"
fi

# Only pgrep exit 1 means "not running". Propagate transport failures.
pi_running() {
  local rc=0
  ssh "$pi" "docker exec solo pgrep -f '$1'" >/dev/null || rc=$?
  if ((rc > 1)); then exit "$rc"; fi
  return "$rc"
}
