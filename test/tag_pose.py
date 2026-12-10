#!/usr/bin/env python3
"""Estimate camera mounting pose relative to the stationary vehicle."""

import argparse
from pathlib import Path
import sys
import threading
import time

import cv2
from cv_bridge import CvBridge, CvBridgeError
import message_filters
import numpy as np
import rosgraph
import rospy
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/apriltag_parking'))
from apriltag_parking.localization import Localizer, Pose, load_tag_map


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=Path(__file__).with_suffix('.yaml'))
    parser.add_argument('--image', default='/camera/color/image_raw')
    parser.add_argument('--camera-info', default='/camera/color/camera_info')
    parser.add_argument('--samples', type=int, default=30)
    parser.add_argument('--settle-seconds', type=float, default=3.0,
                        help='wait after camera topics are connected before collecting poses')
    args = parser.parse_args(rospy.myargv()[1:])
    if args.samples < 1:
        parser.error('--samples must be positive')
    if args.settle_seconds < 0:
        parser.error('--settle-seconds must be nonnegative')

    if not rosgraph.is_master_online():
        raise SystemExit(
            'ROS Master is unavailable. Start ./test/preview_camera.sh in the Jetson desktop '
            'and leave the preview open, then run this command again.')
    rospy.init_node('apriltag_mount_test', anonymous=True)
    localizer = Localizer(load_tag_map(args.config))
    # Approximate measured mount and level forward orientation are an additional PnP seed.
    initial_pose = Pose(np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float),
                        np.array([0.10, 0.09, 0.40]))
    bridge = CvBridge()
    poses = []
    collect_after = time.monotonic() + args.settle_seconds
    latest_frame = [None]
    frame_lock = threading.Lock()
    finished = threading.Event()

    def receive(image, info):
        if finished.is_set():
            return
        if ((image.width, image.height) != (info.width, info.height)
                or image.header.frame_id != info.header.frame_id
                or info.K[0] <= 0 or info.K[4] <= 0
                or (info.distortion_model not in ('plumb_bob', 'rational_polynomial')
                    and any(info.D))):
            rospy.logwarn_throttle(2, 'CameraInfo does not match the RGB image or calibration model')
            return
        try:
            frame = bridge.imgmsg_to_cv2(image, desired_encoding='bgr8')
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            pose = localizer.estimate(gray, np.asarray(info.K).reshape(3, 3),
                                      np.asarray(info.D), initial_pose=initial_pose)
        except (CvBridgeError, cv2.error) as exc:
            rospy.logwarn_throttle(2, str(exc))
            return
        with frame_lock:
            latest_frame[0] = frame
        if time.monotonic() < collect_after:
            return
        if pose is not None:
            poses.append(pose)
            if len(poses) >= args.samples:
                finished.set()

    image_sub = message_filters.Subscriber(args.image, Image, queue_size=1, buff_size=2**22)
    info_sub = message_filters.Subscriber(args.camera_info, CameraInfo, queue_size=5)
    synchronizer = message_filters.TimeSynchronizer([image_sub, info_sub], 10)
    synchronizer.registerCallback(receive)
    if not ( __import__('os').environ.get('DISPLAY') or __import__('os').environ.get('WAYLAND_DISPLAY')):
        raise SystemExit('No graphical desktop detected. Run --locate from a terminal on the Jetson desktop.')
    print(f'Camera ready; waiting {args.settle_seconds:g} s before collecting {args.samples} valid poses.', flush=True)
    deadline = time.monotonic() + args.settle_seconds + 20
    try:
        while not finished.is_set() and time.monotonic() < deadline and not rospy.is_shutdown():
            with frame_lock:
                frame = None if latest_frame[0] is None else latest_frame[0].copy()
            if frame is not None:
                cv2.putText(frame, f'Valid poses: {len(poses)}/{args.samples}', (12, 28),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
                cv2.imshow('AprilTag localization - press q or Esc to exit', frame)
                key = cv2.waitKey(1) & 0xff
                if key in (27, ord('q')):
                    raise SystemExit('Localization cancelled by user.')
            else:
                cv2.waitKey(1)
            time.sleep(0.005)
        if not finished.is_set():
            raise SystemExit(f'Only {len(poses)}/{args.samples} valid poses. Check the topics, tag ID and framing.')
    finally:
        cv2.destroyAllWindows()

    positions = np.stack([pose.position for pose in poses])
    body_rotations = np.stack([pose.rotation[:, [2, 0, 1]] * [1, -1, -1] for pose in poses])
    mean_rotation = Rotation.from_matrix(body_rotations).mean()
    print(f'Valid samples: {len(poses)}')
    print('Camera xyz in vehicle, median (m):', np.round(np.median(positions, axis=0), 4))
    print('Camera xyz standard deviation (m):', np.round(positions.std(axis=0), 4))
    print('Camera roll pitch yaw (deg):', np.round(mean_rotation.as_euler('xyz', degrees=True), 2))
    print('Orientation spread RMS (deg):',
          round(float(np.rad2deg(np.sqrt(np.mean((mean_rotation.inv() * Rotation.from_matrix(body_rotations)).magnitude() ** 2)))), 2))


if __name__ == '__main__':
    main()
