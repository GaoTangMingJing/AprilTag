"""Metric top-down OpenCV map; X up, Y left. No vehicle control."""

import cv2
import numpy as np


class MapView:
    def __init__(self, tags):
        self.tags = tags
        points = np.array([[0., 0.]] + [tag.map_from_tag.position[:2].tolist() for tag in tags.values()])
        self.lower = points.min(axis=0) - 0.8
        self.upper = points.max(axis=0) + 0.8
        self.last_pose = None

    def draw(self, pose, visible_ids):
        canvas = np.full((760, 800, 3), 245, dtype=np.uint8)
        # Include current/last vehicle location in view without clipping it.
        if pose is not None:
            self.last_pose = pose
        lower, upper = self.lower.copy(), self.upper.copy()
        if self.last_pose is not None:
            lower = np.minimum(lower, self.last_pose.position[:2] - 0.5)
            upper = np.maximum(upper, self.last_pose.position[:2] + 0.5)
        scale = min(650 / (upper[0] - lower[0]), 660 / (upper[1] - lower[1]))

        def pixel(xy):
            x, y = xy
            return (int(70 + (upper[1] - y) * scale),
                    int(75 + (upper[0] - x) * scale))

        def text(label, point, color=(60, 60, 60), size=0.48):
            cv2.putText(canvas, label, point, cv2.FONT_HERSHEY_SIMPLEX, size, color, 1, cv2.LINE_AA)

        for x in np.arange(np.ceil(lower[0] * 2) / 2, upper[0] + 0.001, 0.5):
            a, b = pixel((x, lower[1])), pixel((x, upper[1]))
            cv2.line(canvas, a, b, (220, 220, 220), 1)
            text(f'{x:.1f}', (b[0] - 38, b[1] + 4))
        for y in np.arange(np.ceil(lower[1] * 2) / 2, upper[1] + 0.001, 0.5):
            a, b = pixel((lower[0], y)), pixel((upper[0], y))
            cv2.line(canvas, a, b, (220, 220, 220), 1)
            text(f'{y:.1f}', (a[0] - 10, a[1] + 20))
        origin = pixel((0, 0))
        cv2.drawMarker(canvas, origin, (110, 110, 110), cv2.MARKER_CROSS, 14, 2)
        cv2.arrowedLine(canvas, origin, pixel((0.45, 0)), (120, 120, 120), 1, tipLength=0.15)
        cv2.arrowedLine(canvas, origin, pixel((0, 0.45)), (120, 120, 120), 1, tipLength=0.15)
        text('O', (origin[0] + 8, origin[1] + 18))
        text('+X', pixel((0.52, 0)))
        text('+Y', pixel((0, 0.62)))
        for number, tag in self.tags.items():
            centre = tag.map_from_tag.position[:2]
            normal = tag.map_from_tag.rotation[:2, 2]
            tangent = np.array([-normal[1], normal[0]])
            half = np.linalg.norm(tag.corners[0] - tag.corners[1]) / 2
            color = (40, 160, 40) if number in visible_ids else (180, 100, 30)
            cv2.line(canvas, pixel(centre - tangent * half), pixel(centre + tangent * half), color, 5)
            cv2.arrowedLine(canvas, pixel(centre), pixel(centre + normal * 0.28), color, 2, tipLength=0.25)
            pt = pixel(centre)
            text(f'Tag {number}', (pt[0] + 10, pt[1] - 10), color)
        if self.last_pose is not None:
            current = self.last_pose
            yaw = np.arctan2(current.rotation[1, 0], current.rotation[0, 0])
            direction = np.array([np.cos(yaw), np.sin(yaw)])
            color = (40, 150, 40) if pose is not None else (150, 150, 150)
            pt = pixel(current.position[:2])
            cv2.circle(canvas, pt, 6, color, -1)
            cv2.arrowedLine(canvas, pt, pixel(current.position[:2] + direction * 0.35), color, 3, tipLength=0.25)
            text('Vehicle' if pose is not None else 'Last pose', (pt[0] + 10, pt[1] + 15), color)
        text('Parking map | metres | grid 0.5 m | X up, Y left', (18, 25), size=0.6)
        if pose is None:
            text('NO VALID POSE - grey marker is last known only', (18, 50), (40, 40, 210))
        else:
            yaw = np.rad2deg(np.arctan2(pose.rotation[1, 0], pose.rotation[0, 0]))
            text(f'X {pose.position[0]:+.3f}  Y {pose.position[1]:+.3f}  Yaw {yaw:+.1f} deg', (18, 50), (40, 130, 40))
        text('Point/arrow = vehicle reference point/heading; q or Esc exits', (18, 750))
        return canvas
