"""Ideal camera visibility in mm/degrees, independent of ROS and rendering.

camera_link uses +X forward, +Y left, +Z up. Its pose is expressed in base_link
with R = Rz(yaw) Ry(pitch) Rx(roll). Thus pitch=+90 degrees looks down.
Only top-face centres are tested; no range cutoff, occlusion or physics is modelled.
"""

from dataclasses import dataclass
import math

from depalletizing_interfaces.units import deg_to_rad


def finite_number(value, name):
    """Return a float, rejecting booleans and non-finite numeric values."""
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value)):
        raise ValueError(f'{name} must be a finite number')
    return float(value)


@dataclass(frozen=True)
class CameraModel:
    """Camera pose and angular field of view, in mm/degrees in base_link."""

    x: float
    y: float
    z: float
    roll: float
    pitch: float
    yaw: float
    fov_h: float
    fov_v: float

    def __post_init__(self):
        """Validate before using configuration in geometric calculations."""
        for name in self.__dataclass_fields__:
            finite_number(getattr(self, name), f'camera.{name}')
        for name in ('fov_h', 'fov_v'):
            if not 0 < getattr(self, name) < 180:
                raise ValueError(f'camera.{name} must be between 0 and 180 degrees')


def world_to_camera(point, camera):
    """Transform a base_link point to camera_link, keeping millimetre units."""
    if len(point) != 3:
        raise ValueError('point must contain x, y and z')
    x, y, z = (finite_number(v, f'point.{a}') for a, v in zip('xyz', point))
    x, y, z = x - camera.x, y - camera.y, z - camera.z
    # Apply the inverse rotation Rx(-roll) Ry(-pitch) Rz(-yaw).
    sr, cr = math.sin(deg_to_rad(camera.roll)), math.cos(deg_to_rad(camera.roll))
    sp, cp = math.sin(deg_to_rad(camera.pitch)), math.cos(deg_to_rad(camera.pitch))
    sy, cy = math.sin(deg_to_rad(camera.yaw)), math.cos(deg_to_rad(camera.yaw))
    x, y = cy * x + sy * y, -sy * x + cy * y
    x, z = cp * x - sp * z, sp * x + cp * z
    y, z = cr * y + sr * z, -sr * y + cr * z
    return x, y, z


def is_point_visible(point, camera):
    """Test a point against the forward angular FOV, including its edges."""
    forward, left, up = world_to_camera(point, camera)
    if forward <= 0:
        return False
    horizontal = forward * math.tan(deg_to_rad(camera.fov_h) / 2)
    vertical = forward * math.tan(deg_to_rad(camera.fov_v) / 2)
    # Absolute tolerance in mm only accommodates floating-point edge roundoff.
    return (abs(left) <= horizontal + 1e-9
            and abs(up) <= vertical + 1e-9)
