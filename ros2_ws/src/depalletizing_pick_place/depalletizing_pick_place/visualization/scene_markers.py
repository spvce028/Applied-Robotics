"""ROS-independent geometry for the static M4 RViz scene (A3).

Reads the shared scene YAML and produces marker specs in ``base_link``.
Units in YAML are mm/degrees; markers are emitted in metres/radians.
"""

from dataclasses import dataclass
import math
from pathlib import Path

import yaml

from depalletizing_interfaces.units import deg_to_rad, mm_to_m, normalize_deg, normalize_part_yaw
from depalletizing_pick_place.camera.camera_geometry import finite_number
from depalletizing_pick_place.camera.camera_scene import parse_camera_scene
from depalletizing_pick_place.visualization.camera_markers import MarkerSpec


@dataclass(frozen=True)
class SceneBox:
    """Axis-aligned box in scene coordinates, before yaw/tilt."""

    x: float
    y: float
    z_bottom: float
    length: float
    width: float
    height: float
    yaw: float = 0.0


@dataclass(frozen=True)
class SceneShredder:
    """Shredder slot and simplified body, mm/degrees in base_link."""

    x: float
    y: float
    z: float
    yaw: float
    slot_tilt: float
    slot_length: float
    slot_width: float
    slot_height: float
    body_width: float
    body_depth: float
    low_height: float
    high_height: float


@dataclass(frozen=True)
class SceneGeometry:
    """Static scene objects used by RViz visualization."""

    pallet: SceneBox
    parts: tuple
    shredder: SceneShredder


def _mapping(value, name):
    if not isinstance(value, dict):
        raise ValueError(f'{name} must be a mapping')
    return value


def _number(mapping, key, name, positive=False, minimum=None, maximum=None):
    if key not in mapping:
        raise ValueError(f'Missing {name}.{key}')
    value = finite_number(mapping[key], f'{name}.{key}')
    if positive and value <= 0:
        raise ValueError(f'{name}.{key} must be greater than zero')
    if minimum is not None and value < minimum:
        raise ValueError(f'{name}.{key} must be >= {minimum}')
    if maximum is not None and value > maximum:
        raise ValueError(f'{name}.{key} must be <= {maximum}')
    return value


def _quat_z_yaw(yaw_deg):
    half = deg_to_rad(normalize_deg(yaw_deg)) / 2
    return (0.0, 0.0, math.sin(half), math.cos(half))


def _quat_yaw_tilt(yaw_deg, tilt_deg):
    """Apply yaw around Z then tilt around local X (Rz * Rx)."""
    y = deg_to_rad(normalize_deg(yaw_deg)) / 2
    r = deg_to_rad(tilt_deg) / 2
    cy, sy = math.cos(y), math.sin(y)
    cr, sr = math.cos(r), math.sin(r)
    # qz(yaw) * qx(tilt)
    return (cy * sr, sy * sr, sy * cr, cy * cr)


def parse_scene_geometry(data):
    """Parse pallet/parts/shredder geometry from the shared scene YAML."""
    data = _mapping(data, 'scene')
    camera_scene = parse_camera_scene(data)

    pallet = _mapping(data.get('pallet'), 'pallet')
    pallet_box = SceneBox(
        x=_number(pallet, 'x', 'pallet'),
        y=_number(pallet, 'y', 'pallet'),
        z_bottom=_number(pallet, 'z', 'pallet'),
        length=_number(pallet, 'length', 'pallet', positive=True),
        width=_number(pallet, 'width', 'pallet', positive=True),
        height=_number(pallet, 'height', 'pallet', positive=True),
    )

    shredder = _mapping(data.get('shredder'), 'shredder')
    slot_tilt = _number(shredder, 'slot_tilt', 'shredder', minimum=0.0, maximum=90.0)
    slot_length = _number(shredder, 'slot_length', 'shredder', positive=True)
    slot_width = _number(shredder, 'slot_width', 'shredder', positive=True)
    if slot_length < slot_width:
        raise ValueError('shredder.slot_length must be at least slot_width')
    shredder_geom = SceneShredder(
        x=_number(shredder, 'x', 'shredder'),
        y=_number(shredder, 'y', 'shredder'),
        z=_number(shredder, 'z', 'shredder'),
        yaw=normalize_deg(_number(shredder, 'yaw', 'shredder')),
        slot_tilt=slot_tilt,
        slot_length=slot_length,
        slot_width=slot_width,
        slot_height=_number(shredder, 'height', 'shredder'),
        body_width=_number(shredder, 'body_width', 'shredder', positive=True),
        body_depth=_number(shredder, 'body_depth', 'shredder', positive=True),
        low_height=_number(shredder, 'low_height', 'shredder', minimum=0.0),
        high_height=_number(shredder, 'high_height', 'shredder', positive=True),
    )
    if shredder_geom.high_height < shredder_geom.low_height:
        raise ValueError('shredder.high_height must be >= low_height')

    return SceneGeometry(pallet_box, camera_scene.parts, shredder_geom)


def load_scene_geometry(path):
    """Load and validate the full static scene geometry."""
    try:
        data = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    except yaml.YAMLError as error:
        raise ValueError(f'Invalid scene YAML: {error}') from error
    return parse_scene_geometry(data)


def _box_marker(namespace, marker_id, box, color):
    return MarkerSpec(
        namespace, marker_id, kind='cube',
        position=(mm_to_m(box.x), mm_to_m(box.y),
                  mm_to_m(box.z_bottom + box.height / 2)),
        orientation=_quat_z_yaw(box.yaw),
        scale=(mm_to_m(box.length), mm_to_m(box.width), mm_to_m(box.height)),
        color=color,
    )


def scene_markers(scene):
    """Return static scene markers in base_link, metres/radians."""
    markers = [
        _box_marker('scene_pallet', 0, scene.pallet, (0.55, 0.38, 0.2, 0.9)),
    ]

    for index, part in enumerate(scene.parts):
        yaw = deg_to_rad(normalize_part_yaw(part.yaw)) / 2
        orientation = (0.0, 0.0, math.sin(yaw), math.cos(yaw))
        markers.append(MarkerSpec(
            'scene_parts', index, kind='cube',
            position=(mm_to_m(part.x), mm_to_m(part.y),
                      mm_to_m(part.z - part.height / 2)),
            orientation=orientation,
            scale=(mm_to_m(part.length), mm_to_m(part.width), mm_to_m(part.height)),
            color=(0.1, 0.7, 0.2, 0.9),
        ))
        markers.append(MarkerSpec(
            'scene_part_labels', index, kind='text',
            position=(mm_to_m(part.x), mm_to_m(part.y), mm_to_m(part.z + 10)),
            scale=(0.0, 0.0, 0.015), text=part.id, color=(1.0, 1.0, 1.0, 1.0),
        ))

    shredder = scene.shredder
    markers.append(MarkerSpec(
        'scene_shredder_slot', 0, kind='cube',
        position=(mm_to_m(shredder.x), mm_to_m(shredder.y),
                  mm_to_m(shredder.z + shredder.slot_height)),
        orientation=_quat_yaw_tilt(shredder.yaw, shredder.slot_tilt),
        scale=(mm_to_m(shredder.slot_length), mm_to_m(shredder.slot_width), 0.005),
        color=(0.8, 0.1, 0.1, 0.7),
    ))
    # Simplified body envelope; real cardboard geometry is measured separately.
    body = SceneBox(
        x=shredder.x, y=shredder.y, z_bottom=shredder.z,
        length=shredder.body_width, width=shredder.body_depth,
        height=shredder.high_height, yaw=shredder.yaw,
    )
    markers.append(_box_marker(
        'scene_shredder_body', 0, body, (0.7, 0.6, 0.45, 0.35)))
    return tuple(markers)
