from pathlib import Path

from apriltag_parking.localization import Localizer, Pose, load_tag_map
import cv2
import numpy as np
import pytest
from scipy.spatial.transform import Rotation


INTRINSICS = np.array([[590.0, 0, 320], [0, 590.0, 240], [0, 0, 1]])
DISTORTION = np.zeros(5)
DICTIONARY = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
BENCH_MAP = Path(__file__).parents[3] / 'config/bench_tags.yaml'


def render(camera_from_map, markers):
    image = np.full((480, 640), 255, dtype=np.uint8)
    for number, tag in markers:
        points = camera_from_map @ tag.map_from_tag
        pixels, _ = cv2.projectPoints(tag.corners, cv2.Rodrigues(points.rotation)[0],
                                      points.position, INTRINSICS, DISTORTION)
        draw = (cv2.aruco.generateImageMarker if hasattr(cv2.aruco, 'generateImageMarker')
                else cv2.aruco.drawMarker)
        marker = draw(DICTIONARY, number, 160)
        source = np.array([[0, 0], [159, 0], [159, 159], [0, 159]], dtype=np.float32)
        warp = cv2.getPerspectiveTransform(source, pixels.reshape(4, 2).astype(np.float32))
        image = np.minimum(image, cv2.warpPerspective(
            marker, warp, (640, 480), flags=cv2.INTER_NEAREST, borderValue=255))
    return image


@pytest.mark.parametrize('camera_center, angle', [
    ([0.9, 0.0, 0.0], 0.0),
    ([0.9, 0.12, 0.03], 0.10),
])
def test_detects_printed_tag_and_recovers_camera_pose(camera_center, angle):
    tags = load_tag_map(BENCH_MAP)
    forward = np.array([[0, 0, -1], [1, 0, 0], [0, -1, 0]], dtype=float)
    garage_from_camera = Pose(
        Rotation.from_euler('z', angle).as_matrix() @ forward, np.array(camera_center))
    localizer = Localizer(tags)
    observed = render(garage_from_camera.inverse(), tags.items())
    pose = localizer.estimate(observed, INTRINSICS, DISTORTION)
    assert pose is not None
    np.testing.assert_allclose(pose.position, garage_from_camera.position, atol=0.065)
    assert Rotation.from_matrix(pose.rotation.T @ garage_from_camera.rotation).magnitude() < 0.07


def test_no_pose_for_unsurveyed_tag_or_blank_frame():
    tags = load_tag_map(BENCH_MAP)
    garage_from_camera = Pose(
        np.array([[0, 0, -1], [1, 0, 0], [0, -1, 0]], dtype=float), np.array([0.9, 0, 0]))
    localizer = Localizer(tags)
    image = render(garage_from_camera.inverse(), [(1, tags[0])])
    assert localizer.estimate(image, INTRINSICS, DISTORTION) is None
    assert localizer.estimate(np.full_like(image, 255), INTRINSICS, DISTORTION) is None


def test_multiple_tags_use_same_garage_frame(tmp_path):
    tag_map = tmp_path / 'tags.yaml'
    tag_map.write_text('''tags:
  - {id: 0, size: 0.10, xyz: [0.0, -0.20, 0.0], yaw: 0.0}
  - {id: 1, size: 0.10, xyz: [0.05, 0.20, 0.10], yaw: 0.0}
''')
    tags = load_tag_map(tag_map)
    garage_from_camera = Pose(
        np.array([[0, 0, -1], [1, 0, 0], [0, -1, 0]], dtype=float), np.array([0.9, 0.0, 0.0]))
    image = render(garage_from_camera.inverse(), tags.items())
    pose = Localizer(tags).estimate(image, INTRINSICS, DISTORTION)
    assert pose is not None
    np.testing.assert_allclose(pose.position, garage_from_camera.position, atol=0.02)
    tags[1].map_from_tag.position[1] += 0.3
    assert Localizer(tags).estimate(image, INTRINSICS, DISTORTION) is None
