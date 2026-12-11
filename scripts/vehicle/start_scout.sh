#!/usr/bin/env bash
set -eo pipefail

motion_name=forward_01.py
motion_timeout=12s
motion_args=(--run)
if [[ "${1:-}" == "--turn-90" ]]; then
    motion_name=turn_90.py
    motion_timeout=20s
    shift
    motion_args+=("$@")
elif [[ "${1:-}" == "--parking" ]]; then
    motion_name=../localization/run_localization.sh
    motion_timeout=150s
    shift
    motion_args=(--parking --run "$@")
elif (( $# > 0 )); then
    echo "Usage: $0 [--turn-90 [--right] | --parking [options]]" >&2
    exit 2
fi

source /opt/ros/noetic/setup.bash
source "$HOME/catkin_ws/devel/setup.bash"

nodes=$(timeout 3s rosnode list 2>/dev/null) || nodes=
if grep -Fxq /scout_base_node <<< "$nodes"; then
    echo "Scout driver is already running. Stop it before starting this test." >&2
    exit 1
fi

can_details=$(ip -details link show dev can0)
if grep -Eq '<([^>]*,)?UP(,|>)' <<< "$can_details"; then
    if ! grep -Eq '^[[:space:]]*bitrate 500000([[:space:]]|$)' <<< "$can_details"; then
        echo "can0 is already up with an unexpected bitrate. Expected 500000 bit/s." >&2
        exit 1
    fi
else
    sudo ip link set can0 up type can bitrate 500000
fi

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
driver_pid=
motion_pid=
cleanup() {
    trap '' INT TERM
    if [[ -n "$motion_pid" ]]; then
        kill -TERM "$motion_pid" 2>/dev/null || true
        wait "$motion_pid" 2>/dev/null || true
    fi
    if [[ -n "$driver_pid" ]]; then
        kill -TERM "$driver_pid" 2>/dev/null || true
        wait "$driver_pid" 2>/dev/null || true
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

# Keep terminal signals on the wrapper so cleanup can stop motion before the driver.
setsid roslaunch scout_bringup scout_mini_robot_base.launch &
driver_pid=$!

deadline=$((SECONDS + 12))
while true; do
    if ! kill -0 "$driver_pid" 2>/dev/null; then
        echo "Scout driver exited before it was ready." >&2
        exit 1
    fi
    nodes=$(timeout 1s rosnode list 2>/dev/null) || nodes=
    if grep -Fxq /scout_base_node <<< "$nodes"; then
        break
    fi
    if (( SECONDS >= deadline )); then
        echo "Timed out waiting for the Scout driver." >&2
        exit 1
    fi
    sleep 0.2
done

timeout --kill-after=2s "$motion_timeout" "$script_dir/$motion_name" "${motion_args[@]}" &
motion_pid=$!
result=0
wait "$motion_pid" || result=$?
motion_pid=
exit "$result"
