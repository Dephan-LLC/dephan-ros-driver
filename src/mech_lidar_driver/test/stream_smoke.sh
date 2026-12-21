#!/usr/bin/env bash
# Run after sourcing install/setup.bash. Use a private local ROS master.
set -eo pipefail
check="$1"
master_port="$2"
shift 2
test_dir="$(cd "$(dirname "$0")" && pwd)"
python="$(command -v python3)"
if [[ -x "$PWD/.venv/bin/python" ]]; then
    python="$PWD/.venv/bin/python"
fi

export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:$master_port
unset ROS_HOSTNAME ROS_NAMESPACE
cd /tmp
rosrun mech_lidar_driver mech_driver --help >/dev/null
timeout --foreground -k 5s 35s roslaunch -p "$master_port" mech_lidar_driver "$@" &
launch_pid=$!
trap 'kill -INT "$launch_pid" 2>/dev/null || true; wait "$launch_pid" || true' EXIT
timeout 25s "$python" "$test_dir/$check.py"
