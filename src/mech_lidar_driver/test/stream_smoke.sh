#!/usr/bin/env bash
# Run after sourcing install/setup.bash. Restrict discovery to this host.
set -eo pipefail
check="$1"
domain="$2"
shift 2
test_dir="$(cd "$(dirname "$0")" && pwd)"
python="$(command -v python3)"
if [[ -x "$PWD/.venv/bin/python" ]]; then
    python="$PWD/.venv/bin/python"
fi

export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID="$domain"
cd /tmp
ros2 run mech_lidar_driver mech_driver --help >/dev/null
timeout --foreground -k 5s 35s ros2 launch mech_lidar_driver "$@" &
launch_pid=$!
trap 'kill -INT "$launch_pid" 2>/dev/null || true; wait "$launch_pid" || true' EXIT
timeout 25s "$python" "$test_dir/$check.py"
