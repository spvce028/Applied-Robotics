"""ROS-independent geometry and lifecycle for camera/detection markers."""

from dataclasses import dataclass
import math

from depalletizing_interfaces.units import deg_to_rad, mm_to_m
from depalletizing_pick_place.camera.camera_detection import validated_parts
from depalletizing_pick_place.camera.camera_geometry import finite_number


@dataclass(frozen=True)
class MarkerSpec:
    """Small typed description converted to a ROS Marker by the view node."""

    namespace: str
    id: int
    kind: str = 'cube'
    action: str = 'add'
    position: tuple = (0.0, 0.0, 0.0)
    orientation: tuple = (0.0, 0.0, 0.0, 1.0)
    scale: tuple = (1.0, 1.0, 1.0)
    color: tuple = (0.1, 0.8, 1.0, 0.6)
    text: str = ''
    points: tuple = ()


def camera_quaternion(camera):
    """Convert the same Rz Ry Rx pose used by visibility into a quaternion."""
    r, p, y = (deg_to_rad(angle) / 2 for angle in (camera.roll, camera.pitch, camera.yaw))
    sr, cr = math.sin(r), math.cos(r)
    sp, cp = math.sin(p), math.cos(p)
    sy, cy = math.sin(y), math.cos(y)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def camera_markers(camera, display_depth_mm=400.0):
    """Describe a body and angular frustum in camera_link, in metres.

    Display depth truncates only the drawing; it is not a sensor range limit.
    """
    depth = mm_to_m(finite_number(display_depth_mm, 'display_depth_mm'))
    if depth <= 0:
        raise ValueError('display_depth_mm must be positive')
    horizontal = depth * math.tan(deg_to_rad(camera.fov_h) / 2)
    vertical = depth * math.tan(deg_to_rad(camera.fov_v) / 2)
    corners = ((depth, -horizontal, -vertical), (depth, horizontal, -vertical),
               (depth, horizontal, vertical), (depth, -horizontal, vertical))
    points = []
    for index, corner in enumerate(corners):
        points.extend(((0.0, 0.0, 0.0), corner))
        points.extend((corner, corners[(index + 1) % 4]))
    return (
        MarkerSpec('camera_body', 0, scale=(0.03, 0.025, 0.02), color=(0.3, 0.3, 0.3, 1.0)),
        MarkerSpec('camera_fov', 0, kind='line_list', scale=(0.002, 0.0, 0.0),
                   points=tuple(points), color=(0.2, 0.7, 1.0, 0.8)),
    )


class DetectionMarkers:
    """Keep stable numeric IDs while visible, deleting obsolete detections."""

    def __init__(self):
        """Start with no displayed detections."""
        self._ids = {}
        self._next_id = 0

    def update(self, parts):
        """Produce base_link markers in metres, including explicit deletions."""
        parts = validated_parts(parts)
        active = {part.id for part in parts}
        markers = []
        namespaces = ('camera_detection_boxes', 'camera_detection_labels',
                      'camera_detection_headings')
        for part_id in sorted(set(self._ids) - active):
            marker_id = self._ids.pop(part_id)
            markers.extend(MarkerSpec(ns, marker_id, action='delete') for ns in namespaces)
        for part in parts:
            if part.id not in self._ids:
                self._ids[part.id] = self._next_id
                self._next_id += 1
            marker_id = self._ids[part.id]
            yaw = deg_to_rad(part.yaw) / 2
            orientation = (0.0, 0.0, math.sin(yaw), math.cos(yaw))
            markers.extend((
                MarkerSpec(namespaces[0], marker_id,
                           position=(mm_to_m(part.x), mm_to_m(part.y),
                                     mm_to_m(part.z - part.height / 2)),
                           orientation=orientation,
                           scale=tuple(mm_to_m(v) for v in
                                       (part.length, part.width, part.height))),
                MarkerSpec(namespaces[1], marker_id, kind='text',
                           position=(mm_to_m(part.x), mm_to_m(part.y), mm_to_m(part.z + 10)),
                           scale=(0.0, 0.0, 0.015), text=part.id, color=(1.0, 1.0, 1.0, 1.0)),
                MarkerSpec(namespaces[2], marker_id, kind='arrow',
                           position=(mm_to_m(part.x), mm_to_m(part.y), mm_to_m(part.z + 2)),
                           orientation=orientation,
                           scale=(mm_to_m(part.length / 2), 0.003, 0.005),
                           color=(1.0, 0.5, 0.0, 1.0)),
            ))
        return tuple(markers)
