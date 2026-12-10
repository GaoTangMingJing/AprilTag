#!/usr/bin/env python3
"""Continuously estimate vehicle pose relative to the fixed AprilTag."""
import os
from pathlib import Path
import sys
import threading
import time

import cv2
from cv_bridge import CvBridge
import message_filters
import numpy as np
import rosgraph
import rospy
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/apriltag_parking'))
from apriltag_parking.localization import Localizer, load_tag_map


def main():
    if not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        raise SystemExit('Run this program from a terminal on the Jetson graphical desktop.')
    if not rosgraph.is_master_online():
        raise SystemExit('ROS Master is unavailable. Use ./test/preview_camera.sh --live to start camera and ROS.')
    rospy.init_node('apriltag_live_localization', anonymous=True)
    localizer = Localizer(load_tag_map(Path(__file__).with_name('live_tag.yaml')))
    bridge = CvBridge()
    lock = threading.Lock()
    latest = {'frame': None, 'pose': None, 'corners': None, 'ids': None, 'stamp': None, 'last_print': 0.0}

    def receive(image, info):
        if ((image.width, image.height) != (info.width, info.height)
                or image.header.frame_id != info.header.frame_id
                or info.K[0] <= 0 or info.K[4] <= 0):
            return
        try:
            frame = bridge.imgmsg_to_cv2(image, 'bgr8')
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            corners, ids, _ = localizer.detect(gray)
            pose = localizer.estimate_detections(
                corners, ids, np.asarray(info.K).reshape(3, 3), np.asarray(info.D))
        except Exception as exc:
            rospy.logwarn_throttle(2, f'Image localization failed: {exc}')
            return
        with lock:
            latest.update(frame=frame, pose=pose, corners=corners, ids=ids, stamp=image.header.stamp.to_sec())

    image_sub = message_filters.Subscriber('/camera/color/image_raw', Image, queue_size=1, buff_size=2**22)
    info_sub = message_filters.Subscriber('/camera/color/camera_info', CameraInfo, queue_size=5)
    sync = message_filters.TimeSynchronizer([image_sub, info_sub], 10)
    sync.registerCallback(receive)
    print('OpenCV AprilTag 36h11, ID 0; displayed pose is camera relative to tag. Press q or Esc to quit.', flush=True)
    try:
        while not rospy.is_shutdown():
            with lock:
                frame = None if latest['frame'] is None else latest['frame'].copy()
                pose, stamp = latest['pose'], latest['stamp']
                corners, ids = latest['corners'], latest['ids']
            if frame is None or time.time() - stamp > 1.0:
                view = np.zeros((480, 640, 3), np.uint8) if frame is None else frame
                cv2.putText(view, 'TAG LOST / NO CURRENT POSE', (12, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
            elif pose is None:
                view = frame
                if ids is not None:
                    cv2.aruco.drawDetectedMarkers(view, corners, ids)
                cv2.putText(view, 'NO VALID TAG POSE', (12, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
            else:
                view = frame
                if ids is not None:
                    cv2.aruco.drawDetectedMarkers(view, corners, ids)
                # Match the laptop preview: express optical camera position in tag frame as forward/left/up.
                position = pose.position[[2, 0, 1]] * [1, -1, -1]
                rotation = pose.rotation[:, [2, 0, 1]] * [1, -1, -1]
                yaw, pitch, roll = Rotation.from_matrix(rotation).as_euler('ZYX', degrees=True)
                label = f'Camera XYZ in tag (m): {position[0]:+.3f}, {position[1]:+.3f}, {position[2]:+.3f}'
                orient = f'Yaw/Pitch/Roll (deg): {yaw:+.1f}, {pitch:+.1f}, {roll:+.1f}'
                cv2.putText(view, label, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
                cv2.putText(view, orient, (12, 56), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
                now = time.monotonic()
                if now - latest['last_print'] >= 0.2:
                    print(f't={stamp:.3f} camera xyz in tag(m)=({position[0]:+.3f}, {position[1]:+.3f}, {position[2]:+.3f}) '
                          f'ypr(deg)=({yaw:+.1f}, {pitch:+.1f}, {roll:+.1f})', flush=True)
                    with lock:
                        latest['last_print'] = now
            cv2.imshow('D435i OpenCV AprilTag - q/Esc to quit', view)
            if cv2.waitKey(1) & 0xff in (27, ord('q')):
                break
            time.sleep(0.005)
    finally:
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
