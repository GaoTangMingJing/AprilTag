#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/noetic/setup.bash
source "$HOME/catkin_ws/devel/setup.bash"

if [[ ! -t 0 ]]; then
    echo "Run this script in an interactive terminal." >&2
    exit 1
fi

driver_pid=
cleanup() {
    if [[ -n "$driver_pid" ]]; then
        kill -TERM "$driver_pid" 2>/dev/null || true
        wait "$driver_pid" 2>/dev/null || true
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

nodes=$(timeout 3s rosnode list 2>/dev/null) || nodes=
if ! grep -Fxq /scout_base_node <<< "$nodes"; then
    can_details=$(ip -details link show dev can0)
    if grep -Eq '<([^>]*,)?UP(,|>)' <<< "$can_details"; then
        if ! grep -Eq '^[[:space:]]*bitrate 500000([[:space:]]|$)' <<< "$can_details"; then
            echo "can0 is already up with an unexpected bitrate. Expected 500000 bit/s." >&2
            exit 1
        fi
    else
        sudo ip link set can0 up type can bitrate 500000
    fi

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
fi

rosrun teleop_twist_keyboard teleop_twist_keyboard.py _speed:=0.3 _turn:=0.3 _repeat_rate:=20.0 _key_timeout:=0.5
