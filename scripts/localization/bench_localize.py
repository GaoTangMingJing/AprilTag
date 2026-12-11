"""D435i RGB localization; optional reverse parking through the ROS 1 Scout driver."""

import argparse
from collections import deque
import signal
from pathlib import Path
import subprocess
import sys
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

PROJECT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
from localization import Localizer, load_tag_map, load_camera_mount
from map_view import MapView
sys.path.insert(0, str(PROJECT / 'scripts/parking'))
from session import ParkingSession
from parking import load_config



class VehiclePoseFilter:
    """Five-frame XY/yaw median followed by exponential smoothing."""
    def __init__(self):
        self.samples = deque(maxlen=10)
        self.smoothed = None

    def reset(self):
        self.samples.clear()
        self.smoothed = None

    def update(self, pose):
        if pose is None:
            self.reset()
            return None
        yaw = float(Rotation.from_matrix(pose.rotation).as_euler('ZYX')[0])
        self.samples.append((pose.position.copy(), yaw))
        points = np.asarray([sample[0] for sample in self.samples])
        angles = np.unwrap([sample[1] for sample in self.samples])
        target = np.array([np.median(points[:, 0]), np.median(points[:, 1]), np.median(angles)])
        if self.smoothed is None:
            self.smoothed = target
        else:
            yaw_delta = np.arctan2(np.sin(target[2]-self.smoothed[2]), np.cos(target[2]-self.smoothed[2]))
            self.smoothed[:2] += 0.35 * (target[:2]-self.smoothed[:2])
            self.smoothed[2] += 0.35 * yaw_delta
        result = pose.position.copy()
        result[:2] = self.smoothed[:2]
        return type(pose)(Rotation.from_euler('z', self.smoothed[2]).as_matrix(), result)


def caption(pose, calibrate=False):
    if pose is None:
        return ('NO VALID TAG POSE',)
    x, y, z = pose.position
    # Change from optical axes (right, down, forward) to forward, left, up.
    rotation = pose.rotation[:, [2, 0, 1]] * [1, -1, -1] if calibrate else pose.rotation
    yaw, pitch, roll = Rotation.from_matrix(rotation).as_euler('ZYX', degrees=True)
    if not calibrate:
        return (f'Vehicle X {x:+.3f}  Y {y:+.3f} m', f'Vehicle Yaw {yaw:+.1f} deg')
    return (f'X {x:+.3f}  Y {y:+.3f}  Z {z:+.3f} m',
            f'Yaw {yaw:+.1f}  Pitch {pitch:+.1f}  Roll {roll:+.1f} deg')


def display_lines(camera_pose, vehicle_pose, calibrate=False):
    if calibrate:
        return caption(camera_pose, True)
    if camera_pose is None:
        return ('NO VALID TAG POSE', 'Vehicle pose: INVALID')
    camera_lines = caption(camera_pose, True)
    return ('Camera ' + camera_lines[0], 'Camera ' + camera_lines[1]) + caption(vehicle_pose)


def run_capture(stream, args, tags):
    calibration = stream.readline().split()
    if len(calibration) != 11:
        raise RuntimeError('No RGB calibration received. See the D435i capture message.')
    width, height = map(int, calibration[:2])
    fx, fy, cx, cy, *coefficients = map(float, calibration[2:])
    intrinsics = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]])
    distortion = np.array(coefficients)
    if min(width, height, fx, fy) <= 0 or not np.isfinite([fx, fy, cx, cy, *coefficients]).all():
        raise RuntimeError('Invalid D435i RGB calibration.')
    print(f'D435i RGB {width}x{height}  |  tags {", ".join(map(str, tags))}', flush=True)

    dictionary = cv2.aruco.DICT_6X6_50 if args.family == 'aruco' else cv2.aruco.DICT_APRILTAG_36h11
    localizer = Localizer(tags, dictionary_id=dictionary)
    camera_from_vehicle = None if args.calibrate else load_camera_mount(PROJECT / 'config/camera_mount.yaml').inverse()
    if not args.calibrate:
        print('Output: camera pose, followed by vehicle pose in configured reference frame; using config/camera_mount.yaml.', flush=True)
    parking_session = ParkingSession(PROJECT / 'config/parking.yaml', args.run) if args.parking else None
    args.parking_session = parking_session
    map_view = MapView(tags, parking_session.config if parking_session else load_config(PROJECT / 'config/parking.yaml')) if args.map_mode and not args.headless else None
    if args.map_mode:
        print('Shared map: X forward, Y left; origin = surveyed initial vehicle position. Map shows XY/Yaw only.', flush=True)
    pose_filter = VehiclePoseFilter()
    previous_visible_ids = None
    frame_bytes = width * height * 3
    start = time.monotonic()
    next_report = start
    positions = []
    rotations = []
    frames = valid = 0
    collect_after = None
    while args.frames is None or frames < args.frames:
        raw = stream.read(frame_bytes)
        if len(raw) != frame_bytes:
            raise RuntimeError('D435i RGB stream ended unexpectedly.')
        frame = np.frombuffer(raw, np.uint8).reshape(height, width, 3)
        if args.calibrate and collect_after is None:
            collect_after = time.monotonic() + 3.0
            print('Vehicle frame calibration: waiting 3 s after first RGB frame, then collecting 30 valid poses.', flush=True)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = localizer.detect(gray)
        known_ids = set() if ids is None else set(ids.ravel().tolist()) & set(tags)
        visible_key = frozenset(known_ids)
        if visible_key != previous_visible_ids:
            pose_filter.reset()
            previous_visible_ids = visible_key
        # Only legacy bench IDs have independent origins; the surveyed map shares a frame.
        multiple_test_tags = not args.calibrate and not args.map_mode and len(known_ids) > 1
        pose = None if multiple_test_tags else localizer.estimate_detections(
            corners, ids, intrinsics, distortion)
        camera_pose = pose
        if pose is not None and not args.calibrate:
            pose = pose @ camera_from_vehicle
            pose = pose_filter.update(pose)
        elif not args.calibrate:
            pose_filter.reset()
        if parking_session is not None:
            pose = parking_session.update(pose)
        lines = display_lines(camera_pose, pose, args.calibrate)
        if parking_session is not None:
            if camera_pose is None and pose is not None:
                lines = ('Camera pose: NO TAG',) + caption(pose)
            lines += parking_session.lines
        frames += 1
        collecting = not args.calibrate or time.monotonic() >= collect_after
        if pose is not None and collecting:
            valid += 1
            if args.frames is not None or args.calibrate:
                positions.append(pose.position)
                rotations.append(pose.rotation[:, [2, 0, 1]] * [1, -1, -1] if args.calibrate else pose.rotation)
        # One status line per second, with the latest frame rather than a cached pose.
        now = time.monotonic()
        if now >= next_report:
            status = lines
            if multiple_test_tags:
                status += ('Show only one test tag at a time',)
            if args.calibrate:
                status += (f'CALIBRATION {valid}/30' if collecting else 'WARMUP',)
            if pose is None and ids is not None:
                status += (f'Detected IDs {ids.ravel().tolist()}',)
            print(' | '.join(status), flush=True)
            next_report = now + 1
        if not args.headless:
            preview = frame.copy()
            if ids is not None:
                cv2.aruco.drawDetectedMarkers(preview, corners, ids)
            color = (80, 230, 80) if pose is not None else (90, 90, 255)
            for index, line in enumerate(lines, start=1):
                origin = (12, index * 27)
                cv2.putText(preview, line, origin, cv2.FONT_HERSHEY_SIMPLEX, 0.60, (0, 0, 0), 4)
                cv2.putText(preview, line, origin, cv2.FONT_HERSHEY_SIMPLEX, 0.60, color, 1)
            if args.calibrate:
                status = f'CALIBRATION {valid}/30' if collecting else 'WARMUP 3 s'
                cv2.putText(preview, status, (12, 90), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
            if multiple_test_tags:
                cv2.putText(preview, 'Show only one test tag at a time', (12, 145), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
            cv2.imshow('D435i AprilTag', preview)
            if map_view is not None:
                cv2.imshow('Parking map', map_view.draw(pose, known_ids, parking_session.lines if parking_session else (), parking_session.source if parking_session else None))
            if cv2.waitKey(1) & 0xFF in (27, ord('q')):
                break
        if parking_session is not None and parking_session.finished:
            break
        if args.calibrate:
            if valid >= 30:
                break
            if time.monotonic() > collect_after + 30:
                raise RuntimeError(f'Calibration incomplete: {valid}/30 valid poses; check tag and framing.')

    if args.calibrate and valid < 30:
        raise RuntimeError(f'Calibration cancelled: {valid}/30 valid poses; no complete result.')
    duration = time.monotonic() - start
    print(f'{frames} RGB frames, {valid} valid poses, {frames / duration:.1f} frames/s',
          flush=True)
    if positions:
        values = np.asarray(positions)
        if args.calibrate:
            print('Estimated camera pose in vehicle frame (X forward, Y left, Z up).', flush=True)
        else:
            print('Vehicle pose in shared map frame.' if args.map_mode else 'Vehicle pose in current tag reference frame.', flush=True)
        print('XYZ mean (m):', np.round(values.mean(axis=0), 4), flush=True)
        print('XYZ standard deviation (m):', np.round(values.std(axis=0), 4), flush=True)
        mean_rotation = Rotation.from_matrix(np.asarray(rotations)).mean()
        print('Yaw Pitch Roll mean (deg):', np.round(mean_rotation.as_euler('ZYX', degrees=True), 2), flush=True)
        spread = (mean_rotation.inv() * Rotation.from_matrix(np.asarray(rotations))).magnitude()
        print(f'Orientation spread RMS (deg): {np.rad2deg(np.sqrt(np.mean(spread ** 2))):.2f}', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path, help=argparse.SUPPRESS)
    parser.add_argument('--headless', action='store_true', help='Print results without a preview.')
    parser.add_argument('--frames', type=int, help='Stop after this number of RGB frames.')
    parser.add_argument('--calibrate', action='store_true', help='Use surveyed vehicle-frame tag pose; wait 3 s and collect 30 valid poses.')
    parser.add_argument('--family', choices=['apriltag', 'aruco'], default='apriltag', help='AprilTag 36h11 or ArUco 6x6-50.')
    parser.add_argument('--single-tag', action='store_true', help='Legacy independent AprilTag ID 0-9 test, without shared map.')
    parser.add_argument('--parking', action='store_true', help='Reverse-parking preview with shared map.')
    parser.add_argument('--run', action='store_true', help='Actually send ROS velocity commands; requires --parking.')
    args = parser.parse_args()
    if args.run and not args.parking:
        parser.error('--run requires --parking')
    if args.parking and (args.calibrate or args.single_tag or args.family != 'apriltag'):
        parser.error('--parking requires the shared AprilTag map')
    def terminate(_number, _frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, terminate)
    args.parking_session = None
    if args.single_tag and (args.calibrate or args.family != 'apriltag'):
        parser.error('--single-tag is for AprilTag preview only')
    args.map_mode = not args.calibrate and args.family == 'apriltag' and not args.single_tag
    if args.calibrate and args.frames is not None:
        parser.error('--calibrate already collects 30 valid poses; omit --frames')
    if args.frames is not None and args.frames < 1:
        parser.error('--frames must be positive')
    if args.calibrate:
        config = 'aruco_vehicle_calibration.yaml' if args.family == 'aruco' else 'vehicle_calibration.yaml'
    elif args.map_mode:
        config = 'parking_map.yaml'
    else:
        config = 'aruco_tags.yaml' if args.family == 'aruco' else 'bench_tags.yaml'
    tags = load_tag_map(PROJECT / 'config' / config)
    print(f'Family: {args.family}; tag configuration: {config}', flush=True)
    with subprocess.Popen([args.capture], stdout=subprocess.PIPE) as process:
        try:
            run_capture(process.stdout, args, tags)
        except KeyboardInterrupt:
            return
        finally:
            if args.parking_session is not None:
                args.parking_session.close()
            process.terminate()
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
            if not args.headless:
                cv2.destroyAllWindows()


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError, ValueError, cv2.error) as error:
        sys.exit(str(error))
