"""Estimate an optical camera pose from surveyed square markers."""

from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np
from scipy.spatial.transform import Rotation
import yaml


@dataclass
class Pose:
    """Rigid transform taking points in the child frame into the parent frame."""

    rotation: np.ndarray
    position: np.ndarray

    def inverse(self):
        rotation = self.rotation.T
        return Pose(rotation, -rotation @ self.position)

    def __matmul__(self, child):
        return Pose(self.rotation @ child.rotation,
                    self.rotation @ child.position + self.position)

    def apply(self, points):
        return points @ self.rotation.T + self.position


@dataclass
class Tag:
    map_from_tag: Pose
    corners: np.ndarray


def load_tag_map(path):
    document = yaml.safe_load(Path(path).read_text())
    if not isinstance(document, dict) or not isinstance(document.get('tags'), list):
        raise ValueError('Expected a YAML mapping with a tags list')
    tags = {}
    for entry in document['tags']:
        number = entry['id']
        if type(number) is not int or not 0 <= number < 587 or number in tags:
            raise ValueError(f'Invalid or repeated tag36h11 ID: {number}')
        xyz = np.array(entry['xyz'], dtype=np.float64)
        size = float(entry['size'])
        yaw = float(entry['yaw'])
        in_plane = float(entry.get('in_plane', 0.0))
        if xyz.shape != (3,) or not np.isfinite(xyz).all() or not np.isfinite([size, yaw, in_plane]).all() or size <= 0:
            raise ValueError(f'Invalid size or map pose for tag {number}')
        # At yaw zero the tag faces map +X. Its printed right/up axes are +Y/+Z.
        upright = np.eye(3)[:, [1, 2, 0]]
        # Rotate marker's canonical printed axes about its outward normal. Radians.
        rotation = (Rotation.from_euler('z', yaw).as_matrix() @ upright
                    @ Rotation.from_euler('z', in_plane).as_matrix())
        half = size / 2
        square = np.array([[-half, half, 0], [half, half, 0],
                           [half, -half, 0], [-half, -half, 0]])
        tags[number] = Tag(Pose(rotation, xyz), square)
    if not tags:
        raise ValueError('At least one surveyed tag is required')
    return tags


class Localizer:
    def __init__(self, tags, min_edge_px=16.0, max_corner_error_px=3.0, dictionary_id=None):
        self.tags = tags
        self.min_edge_px = float(min_edge_px)
        self.max_corner_error_px = float(max_corner_error_px)
        if not all(np.isfinite(v) and v > 0 for v in (self.min_edge_px, self.max_corner_error_px)):
            raise ValueError('Image quality limits must be finite and positive')
        dictionary = cv2.aruco.getPredefinedDictionary(
            cv2.aruco.DICT_APRILTAG_36h11 if dictionary_id is None else dictionary_id)
        if hasattr(cv2.aruco, 'ArucoDetector'):
            parameters = cv2.aruco.DetectorParameters()
            parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self.detect = cv2.aruco.ArucoDetector(dictionary, parameters).detectMarkers
        else:
            parameters = cv2.aruco.DetectorParameters_create()
            parameters.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self.detect = lambda image: cv2.aruco.detectMarkers(
                image, dictionary, parameters=parameters)

    def estimate(self, image, intrinsics, distortion, initial_pose=None):
        corners, ids, _ = self.detect(image)
        return self.estimate_detections(corners, ids, intrinsics, distortion, initial_pose)

    def estimate_detections(self, corners, ids, intrinsics, distortion, initial_pose=None):
        if ids is None:
            return None
        observed = {}
        duplicates = set()
        for number, quad in zip(ids.ravel(), corners):
            if number not in self.tags:
                continue
            if number in observed:
                duplicates.add(number)
            observed[number] = quad.reshape(4, 2).astype(np.float64)
        observations = [
            (self.tags[number], pixels) for number, pixels in observed.items()
            if number not in duplicates and np.min(np.linalg.norm(
                pixels - np.roll(pixels, 1, axis=0), axis=1)) >= self.min_edge_px
        ]
        if not observations:
            return None

        map_points = np.concatenate([tag.map_from_tag.apply(tag.corners)
                                     for tag, _ in observations])
        image_points = np.concatenate([pixels for _, pixels in observations])
        candidates = []
        if initial_pose is not None:
            candidates.append(initial_pose.inverse())
        for tag, pixels in observations:
            _, rotations, positions, _ = cv2.solvePnPGeneric(
                tag.corners, pixels, intrinsics, distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE,
                reprojectionError=np.empty((2, 1), dtype=np.float64))
            for rotation, position in zip(rotations, positions):
                if not (np.isfinite(rotation).all() and np.isfinite(position).all()):
                    continue
                camera_from_tag = Pose(cv2.Rodrigues(rotation)[0], position.ravel())
                camera_from_map = camera_from_tag @ tag.map_from_tag.inverse()
                if self.visible(camera_from_map, observations, map_points):
                    candidates.append(camera_from_map)
        if not candidates:
            return None

        def errors(pose):
            projected, _ = cv2.projectPoints(map_points, cv2.Rodrigues(pose.rotation)[0],
                                             pose.position, intrinsics, distortion)
            return np.linalg.norm(projected.reshape(-1, 2) - image_points, axis=1)

        refined = []
        for seed in candidates:
            success, rotation, position = cv2.solvePnP(
                map_points, image_points, intrinsics, distortion,
                cv2.Rodrigues(seed.rotation)[0], seed.position.reshape(3, 1).copy(),
                useExtrinsicGuess=True, flags=cv2.SOLVEPNP_ITERATIVE)
            if success:
                pose = Pose(cv2.Rodrigues(rotation)[0], position.ravel())
                if self.visible(pose, observations, map_points):
                    corner_errors = errors(pose)
                    if np.all(corner_errors <= self.max_corner_error_px):
                        refined.append((np.linalg.norm(corner_errors), pose))
        if not refined:
            return None

        best = min(refined, key=lambda item: item[0])
        if len(observations) == 1 and initial_pose is not None:
            def continuity(item):
                camera = item[1].inverse()
                translation = np.linalg.norm(camera.position - initial_pose.position)
                angular = Rotation.from_matrix(
                    initial_pose.rotation.T @ camera.rotation).magnitude()
                return translation + 0.5 * angular

            close = [item for item in refined if item[0] <= best[0] + 0.5]
            best = min(close, key=continuity)
        return best[1].inverse()

    @staticmethod
    def visible(camera_from_map, observations, map_points):
        camera_center = camera_from_map.inverse().position
        return np.all(camera_from_map.apply(map_points)[:, 2] > 0) and all(
            tag.map_from_tag.rotation[:, 2] @ (camera_center - tag.map_from_tag.position) > 0
            for tag, _ in observations
        )


def load_camera_mount(path):
    """Return vehicle_from_optical_camera using the saved FLU installation pose."""
    document = yaml.safe_load(Path(path).read_text())
    position = np.asarray(document['xyz_m'], dtype=float)
    ypr = np.asarray(document['yaw_pitch_roll_deg'], dtype=float)
    if position.shape != (3,) or ypr.shape != (3,) or not np.isfinite(position).all() or not np.isfinite(ypr).all():
        raise ValueError('Camera mount must contain finite xyz_m and yaw_pitch_roll_deg vectors')
    body_from_optical = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], dtype=float)
    rotation = Rotation.from_euler('ZYX', ypr, degrees=True).as_matrix() @ body_from_optical
    return Pose(rotation, position)
