#!/usr/bin/env python3
"""Send one low-speed straight command using the existing ROS 1 Scout driver."""

import argparse
import signal
import threading
import time


TOPIC = "/cmd_vel"
DRIVER = "/scout_base_node"
SPEED_MPS = 0.10
DURATION_S = 1.0
PERIOD_S = 0.05


def drive_straight(publisher, stop_requested, twist_type):
    command = twist_type()
    command.linear.x = SPEED_MPS
    deadline = time.monotonic() + DURATION_S
    try:
        while not stop_requested.is_set():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            if publisher.get_num_connections() == 0:
                raise RuntimeError("Scout command subscriber disconnected")
            publisher.publish(command)
            stop_requested.wait(min(PERIOD_S, remaining))
    finally:
        stop = twist_type()
        for _ in range(5):
            publisher.publish(stop)
            time.sleep(PERIOD_S)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", action="store_true", help="enable the one-second motion test")
    args = parser.parse_args()

    import rospy
    from geometry_msgs.msg import Twist
    from scout_msgs.msg import ScoutStatus

    stop_requested = threading.Event()

    def request_stop(_signal_number, _frame):
        stop_requested.set()

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    try:
        rospy.init_node("scout_straight_test", anonymous=True, disable_signals=True)
        if (rospy.get_param(DRIVER + "/simulated_robot", True)
                or rospy.get_param(DRIVER + "/port_name", "") != "can0"):
            raise RuntimeError("expected the real Scout driver on can0")
        feedback = rospy.wait_for_message("/scout_status", ScoutStatus, timeout=3.0)
        if feedback.battery_voltage <= 0 or feedback.fault_code != 0:
            raise RuntimeError(
                f"Scout feedback not ready: voltage={feedback.battery_voltage:.2f} V, "
                f"fault_code={feedback.fault_code}"
            )
        print(f"Scout feedback OK: battery {feedback.battery_voltage:.2f} V", flush=True)
        if not args.run or stop_requested.is_set():
            return 0

        publisher = rospy.Publisher(TOPIC, Twist, queue_size=1)
        deadline = time.monotonic() + 3.0
        while publisher.get_num_connections() == 0:
            if stop_requested.wait(PERIOD_S):
                return 130
            if time.monotonic() >= deadline:
                raise RuntimeError("no subscriber connected to /cmd_vel")

        print(f"Driving straight at {SPEED_MPS:.2f} m/s for {DURATION_S:.1f} s", flush=True)
        drive_straight(publisher, stop_requested, Twist)
        print("Zero velocity sent", flush=True)
        return 130 if stop_requested.is_set() else 0
    except (RuntimeError, rospy.ROSException) as exc:
        parser.exit(1, f"Scout test: {exc}\n")


if __name__ == "__main__":
    raise SystemExit(main())
