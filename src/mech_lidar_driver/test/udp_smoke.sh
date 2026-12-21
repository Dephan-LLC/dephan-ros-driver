#!/usr/bin/env bash
# Run after sourcing install/setup.bash. Restrict discovery to this host.
set -eo pipefail
test_dir="$(cd "$(dirname "$0")" && pwd)"
python="$(command -v python3)"
if [[ -x "$PWD/.venv/bin/python" ]]; then
    python="$PWD/.venv/bin/python"
fi

export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=97
cd /tmp
ros2 run mech_lidar_driver mech_driver --help >/dev/null
timeout --foreground -k 5s 35s ros2 launch mech_lidar_driver udp.launch.py \
    source_ip:=127.0.0.1 udp_port:=51007 &
launch_pid=$!
trap 'kill -INT "$launch_pid" 2>/dev/null || true; wait "$launch_pid" || true' EXIT
timeout 25s "$python" "$test_dir/udp_smoke.py"
