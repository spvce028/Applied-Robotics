"""Validated detection snapshots and ideal visibility, without ROS."""

from dataclasses import dataclass

from depalletizing_interfaces.units import normalize_part_yaw
from depalletizing_pick_place.camera.camera_geometry import finite_number, is_point_visible
from depalletizing_pick_place.camera.camera_scene import ScenePart


@dataclass(frozen=True)
class CameraPart(ScenePart):
    """Immutable observation compatible with the existing detection message."""

    confidence: float = 1.0


def validated_parts(parts):
    """Copy a complete snapshot, checking IDs, finite poses and dimensions."""
    result = []
    seen = set()
    for part in parts:
        part_id = getattr(part, 'id', None)
        if not isinstance(part_id, str) or not part_id.strip():
            raise ValueError('Every part needs a nonempty string id')
        if part_id in seen:
            raise ValueError(f'Duplicate part id {part_id!r}')
        seen.add(part_id)
        values = {name: finite_number(getattr(part, name, None), f'{part_id}.{name}')
                  for name in ('x', 'y', 'z', 'yaw', 'length', 'width', 'height')}
        if min(values[name] for name in ('length', 'width', 'height')) <= 0:
            raise ValueError(f'{part_id}: dimensions must be positive')
        if values['length'] < values['width']:
            raise ValueError(f'{part_id}: length must be at least width')
        confidence = finite_number(getattr(part, 'confidence', 1.0), 'confidence')
        if not 0 <= confidence <= 1:
            raise ValueError('confidence must be in [0, 1]')
        values['yaw'] = normalize_part_yaw(values['yaw'])
        result.append(CameraPart(id=part_id, confidence=confidence, **values))
    return tuple(result)


class DetectionSource:
    """Store complete scene snapshots and refuse missing/stale scene data."""

    def __init__(self, camera, timeout=2.0):
        """Configure angular visibility and the maximum source age in seconds."""
        self.camera = camera
        self.timeout = finite_number(timeout, 'scene_timeout')
        if self.timeout <= 0:
            raise ValueError('scene_timeout must be positive')
        self.invalidate()

    def invalidate(self):
        """Require a new valid snapshot after malformed data or a clock reset."""
        self._parts = None
        self._stamp = None

    def update(self, parts, stamp, now):
        """Replace the whole view, never merge it with an older object list."""
        self.invalidate()
        stamp = finite_number(stamp, 'scene stamp')
        now = finite_number(now, 'current time')
        if not 0 <= now - stamp <= self.timeout:
            raise ValueError('Scene timestamp is stale or in the future')
        self._parts = validated_parts(parts)
        self._stamp = stamp

    def visible(self, now):
        """Return visible parts, or raise LookupError until a fresh scene exists."""
        now = finite_number(now, 'current time')
        if self._parts is None:
            raise LookupError('Waiting for a valid scene snapshot')
        if not 0 <= now - self._stamp <= self.timeout:
            self.invalidate()
            raise LookupError('Scene snapshot expired or the clock moved backwards')
        return tuple(part for part in self._parts
                     if is_point_visible((part.x, part.y, part.z), self.camera))
