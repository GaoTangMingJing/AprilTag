#!/usr/bin/env python3
"""Open-loop Scout 90-degree turn: integrate commands, without tags or IMU."""

import argparse
import math
import signal
import threading
import time

DRIVER = "/scout_base_node"
PERIOD = 0.05
ANGULAR_SPEED = 0.3
ANGLE = math.pi / 2


def turn(publisher, stop_requested, twist_type, check_feedback, right=False):
    """Publish constant angular velocity, then repeated zero on all exit paths."""
    omega = -ANGULAR_SPEED if right else ANGULAR_SPEED
    duration = ANGLE / ANGULAR_SPEED
    command = twist_type()
    command.angular.z = omega
    started = None
    try:
        if stop_requested.is_set():
            return 0.0
        check_feedback()
        if publisher.get_num_connections() == 0:
            raise RuntimeError("Scout command subscriber disconnected")
        publisher.publish(command)
        started = time.monotonic()
        deadline = started + duration
        while not stop_requested.is_set():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                break
            if stop_requested.wait(min(PERIOD, remaining)):
                break
            if time.monotonic() >= deadline:
                break
            check_feedback()
            if publisher.get_num_connections() == 0:
                raise RuntimeError("Scout command subscriber disconnected")
            publisher.publish(command)
    finally:
        stopped = time.monotonic()
        zero = twist_type()
        for _ in range(5):
            publisher.publish(zero)
            time.sleep(PERIOD)
        if started is not None:
            # This is commanded motion only, not a measured vehicle angle.
            predicted = math.degrees(omega * (stopped - started))
            print(f"Command odometry: dx=0, dy=0, integrated yaw={predicted:+.2f} deg (NOT measured)", flush=True)
            print("Zero velocity sent", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run", action="store_true", help="actually execute the turn")
    parser.add_argument("--right", action="store_true", help="clockwise/right turn instead of left")
    args = parser.parse_args()
    direction = "RIGHT -90" if args.right else "LEFT +90"
    print(f"Plan: {direction} deg, linear=0 m/s, angular={ANGULAR_SPEED:.2f} rad/s, duration={ANGLE / ANGULAR_SPEED:.3f} s.", flush=True)
    if not args.run:
        print("Preview only. Use ./scripts/vehicle/run_turn_90.sh to execute.", flush=True)
        return 0

    import rospy
    from geometry_msgs.msg import Twist
    from scout_msgs.msg import ScoutStatus

    stop_requested = threading.Event()
    feedback_ready = threading.Event()
    feedback = {}
    lock = threading.Lock()

    def request_stop(_number, _frame):
        stop_requested.set()

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    rospy.init_node("scout_turn_90_test", anonymous=True, disable_signals=True)

    def receive(message):
        with lock:
            feedback.update(stamp=time.monotonic(), voltage=message.battery_voltage, fault=message.fault_code)
        feedback_ready.set()

    def check_feedback():
        with lock:
            state = feedback.copy()
        if not state or time.monotonic() - state["stamp"] > 0.5:
            raise RuntimeError("Scout status is stale")
        if state["voltage"] <= 0 or state["fault"] != 0:
            raise RuntimeError("Scout feedback reports invalid voltage or a fault")

    try:
        if (rospy.get_param(DRIVER + "/simulated_robot", True)
                or rospy.get_param(DRIVER + "/port_name", "") != "can0"):
            raise RuntimeError("expected real Scout driver on can0")
        subscriber = rospy.Subscriber("/scout_status", ScoutStatus, receive, queue_size=1)
        if not feedback_ready.wait(3.0):
            raise RuntimeError("no Scout status received")
        check_feedback()
        _, _, state = rospy.get_master().getSystemState()
        others = [node for topic, nodes in state[0] if topic == "/cmd_vel"
                  for node in nodes if node != rospy.get_name()]
        if others:
            raise RuntimeError("stop other /cmd_vel publishers first: " + ", ".join(others))
        publisher = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
        deadline = time.monotonic() + 3.0
        while publisher.get_num_connections() == 0:
            if stop_requested.wait(PERIOD):
                return 130
            if time.monotonic() >= deadline:
                raise RuntimeError("no /cmd_vel subscriber")
        if stop_requested.is_set():
            return 130
        print("Turning now. Ctrl+C stops. Observe actual rotation independently.", flush=True)
        turn(publisher, stop_requested, Twist, check_feedback, args.right)
        subscriber.unregister()
        return 130 if stop_requested.is_set() else 0
    except (RuntimeError, rospy.ROSException) as exc:
        parser.exit(1, f"Turn test: {exc}\n")


if __name__ == "__main__":
    raise SystemExit(main())
