#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/noetic/setup.bash
source ~/catkin_ws/devel/setup.bash

mode=preview
case "${1:-}" in
    --check) mode=check; shift ;;
    --locate) mode=locate; shift ;;
    --live) mode=live; shift ;;
    "") ;;
    *) echo "Usage: $0 [--check | --locate [tag_pose.py options] | --live]" >&2; exit 2 ;;
esac

if [[ "$mode" == preview && -z "${DISPLAY:-}" && -z "${WAYLAND_DISPLAY:-}" ]]; then
    echo "Run from the Jetson graphical desktop terminal, or use --locate for text output." >&2
    exit 1
fi

camera_pid=
cleanup() {
    if [[ -n "$camera_pid" ]]; then
        kill -TERM "$camera_pid" 2>/dev/null || true
        wait "$camera_pid" 2>/dev/null || true
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

topic=/camera/color/image_raw
if ! timeout 4s rostopic info "$topic" 2>/dev/null | awk '
    /^Publishers:/ { publishers=1; next }
    /^Subscribers:/ { publishers=0 }
    publishers && /^ *\*/ { found=1 }
    END { exit !found }
'; then
    echo "Starting RealSense RGB driver; waiting for the stream..."
    setsid roslaunch realsense2_camera rs_camera.launch enable_color:=true enable_depth:=false enable_infra1:=false enable_infra2:=false enable_gyro:=false enable_accel:=false color_width:=1280 color_height:=720 color_fps:=30 &
    camera_pid=$!
    deadline=$((SECONDS + 30))
    until timeout 2s rostopic type "$topic" >/dev/null 2>&1; do
        if ! kill -0 "$camera_pid" 2>/dev/null || (( SECONDS >= deadline )); then
            echo "RGB topic is unavailable. Check the RealSense launch output." >&2
            exit 1
        fi
        sleep 0.2
    done
fi

if [[ "$mode" == locate || "$mode" == live ]]; then
    script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
    if [[ "$mode" == live ]]; then
        python3 "$script_dir/live_localization.py" "$@"
    else
        python3 "$script_dir/tag_pose.py" "$@"
    fi
    exit
fi

python3 - "$topic" "$mode" <<'PY'
import sys
import threading
import cv2
import rospy
from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo, Image

rospy.init_node('apriltag_camera_preview', anonymous=True)
topic = sys.argv[1]
bridge = CvBridge()
try:
    latest = rospy.wait_for_message(topic, Image, timeout=20)
except rospy.ROSException as exc:
    raise SystemExit(f'No RGB frames on {topic}: {exc}')

if sys.argv[2] == 'check':
    import message_filters

    synced = threading.Event()

    def report(image, info):
        frame = bridge.imgmsg_to_cv2(image, 'bgr8')
        if frame.shape[:2] == (info.height, info.width) and info.K[0] > 0 and info.K[4] > 0:
            print(f'RGB frame and synchronized CameraInfo verified: {info.width}x{info.height}', flush=True)
            synced.set()

    image_sub = message_filters.Subscriber(topic, Image, queue_size=1, buff_size=2**22)
    info_sub = message_filters.Subscriber('/camera/color/camera_info', CameraInfo, queue_size=5)
    sync = message_filters.TimeSynchronizer([image_sub, info_sub], 10)
    sync.registerCallback(report)
    if not synced.wait(12):
        raise SystemExit('No synchronized RGB frame and CameraInfo received')
    sys.exit(0)


def receive(message):
    global latest
    latest = message

subscriber = rospy.Subscriber(topic, Image, receive, queue_size=1, buff_size=2**22)
try:
    while not rospy.is_shutdown():
        cv2.imshow('D435i RGB - Esc to exit', bridge.imgmsg_to_cv2(latest, 'bgr8'))
        if cv2.waitKey(30) & 0xff == 27:
            break
finally:
    subscriber.unregister()
    cv2.destroyAllWindows()
PY
