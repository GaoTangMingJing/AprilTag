"""Preview AprilTag camera poses from the D435i RGB feed without ROS."""

import argparse
from pathlib import Path
import subprocess
import sys
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

PROJECT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT / 'src/apriltag_parking'))
from apriltag_parking.localization import Localizer, load_tag_map


def caption(pose):
    if pose is None:
        return ('NO VALID TAG POSE',)
    x, y, z = pose.position
    # Change from optical axes (right, down, forward) to forward, left, up.
    rotation = pose.rotation[:, [2, 0, 1]] * [1, -1, -1]
    yaw, pitch, roll = Rotation.from_matrix(rotation).as_euler('ZYX', degrees=True)
    return (f'X {x:+.3f}  Y {y:+.3f}  Z {z:+.3f} m',
            f'Yaw {yaw:+.1f}  Pitch {pitch:+.1f}  Roll {roll:+.1f} deg')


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

    localizer = Localizer(tags)
    frame_bytes = width * height * 3
    start = time.monotonic()
    next_report = start
    positions = []
    frames = valid = 0
    while args.frames is None or frames < args.frames:
        raw = stream.read(frame_bytes)
        if len(raw) != frame_bytes:
            raise RuntimeError('D435i RGB stream ended unexpectedly.')
        frame = np.frombuffer(raw, np.uint8).reshape(height, width, 3)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = localizer.detect(gray)
        pose = localizer.estimate_detections(corners, ids, intrinsics, distortion)
        frames += 1
        if pose is not None:
            valid += 1
            if args.frames is not None:
                positions.append(pose.position)
        # One status line per second, with the latest frame rather than a cached pose.
        now = time.monotonic()
        if now >= next_report:
            status = caption(pose)
            if pose is None and ids is not None:
                status += (f'Detected IDs {ids.ravel().tolist()}',)
            print(' | '.join(status), flush=True)
            next_report = now + 1
        if not args.headless:
            preview = frame.copy()
            if ids is not None:
                cv2.aruco.drawDetectedMarkers(preview, corners, ids)
            color = (80, 230, 80) if pose is not None else (90, 90, 255)
            for index, line in enumerate(caption(pose), start=1):
                origin = (12, index * 27)
                cv2.putText(preview, line, origin, cv2.FONT_HERSHEY_SIMPLEX, 0.60, (0, 0, 0), 4)
                cv2.putText(preview, line, origin, cv2.FONT_HERSHEY_SIMPLEX, 0.60, color, 1)
            cv2.imshow('D435i AprilTag', preview)
            if cv2.waitKey(1) & 0xFF in (27, ord('q')):
                break

    duration = time.monotonic() - start
    print(f'{frames} RGB frames, {valid} valid poses, {frames / duration:.1f} frames/s',
          flush=True)
    if positions:
        x_values = np.asarray(positions)[:, 0]
        print(f'X mean {x_values.mean():.4f} m, standard deviation {x_values.std():.4f} m',
              flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('capture', type=Path, help=argparse.SUPPRESS)
    parser.add_argument('--headless', action='store_true', help='Print results without a preview.')
    parser.add_argument('--frames', type=int, help='Stop after this number of RGB frames.')
    args = parser.parse_args()
    if args.frames is not None and args.frames < 1:
        parser.error('--frames must be positive')
    tags = load_tag_map(PROJECT / 'config/bench_tags.yaml')
    with subprocess.Popen([args.capture], stdout=subprocess.PIPE) as process:
        try:
            run_capture(process.stdout, args, tags)
        except KeyboardInterrupt:
            return
        finally:
            process.terminate()
            if not args.headless:
                cv2.destroyAllWindows()


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError, ValueError, cv2.error) as error:
        sys.exit(str(error))
