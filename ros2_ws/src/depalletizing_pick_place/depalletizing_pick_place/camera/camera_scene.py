"""Read the camera-relevant subset of the shared plain scene YAML.

This is an initial scene snapshot, not an authoritative runtime scene server.
Other areas retain ownership of attachment/removal, grasping and placement.
"""

from collections.abc import Mapping
from dataclasses import dataclass
from pathlib import Path

import yaml

from depalletizing_interfaces.units import normalize_part_yaw
from depalletizing_pick_place.camera.camera_geometry import CameraModel, finite_number


@dataclass(frozen=True)
class ScenePart:
    """Object top-face pose and dimensions in mm/degrees in base_link."""

    id: str
    x: float
    y: float
    z: float
    yaw: float
    length: float
    width: float
    height: float


@dataclass(frozen=True)
class CameraScene:
    """Immutable initial camera configuration and available scene objects."""

    camera: CameraModel
    parts: tuple[ScenePart, ...]


def _mapping(value, name):
    if not isinstance(value, Mapping):
        raise ValueError(f'{name} must be a mapping')
    return value


def _number(mapping, key, name, positive=False):
    if key not in mapping:
        raise ValueError(f'Missing {name}.{key}')
    value = finite_number(mapping[key], f'{name}.{key}')
    if positive and value <= 0:
        raise ValueError(f'{name}.{key} must be greater than zero')
    return value


def _id(value, name):
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f'{name} must be a nonempty string')
    return value


def parse_camera_scene(data):
    """Validate and decode current scene fields without mutating input data."""
    data = _mapping(data, 'scene')
    camera_data = _mapping(data.get('camera'), 'camera')
    camera = CameraModel(**{
        field: _number(camera_data, field, 'camera')
        for field in CameraModel.__dataclass_fields__
    })
    pallet = _mapping(data.get('pallet'), 'pallet')
    pallet_top = (_number(pallet, 'z', 'pallet')
                  + _number(pallet, 'height', 'pallet', positive=True))
    catalog = _mapping(data.get('parts_by_tag'), 'parts_by_tag')
    sizes = {}
    for tag, raw in catalog.items():
        tag = _id(tag, 'parts_by_tag key')
        dimensions = _mapping(raw, f'parts_by_tag.{tag}')
        size = tuple(_number(dimensions, field, f'parts_by_tag.{tag}', positive=True)
                     for field in ('length', 'width', 'height'))
        if size[0] < size[1]:
            raise ValueError(f'parts_by_tag.{tag}.length must be at least width')
        sizes[tag] = size
    instances = data.get('parts')
    if not isinstance(instances, list):
        raise ValueError('parts must be a list')
    parts = []
    seen = set()
    for index, raw in enumerate(instances):
        name = f'parts[{index}]'
        part = _mapping(raw, name)
        tag = _id(part.get('tag'), f'{name}.tag')
        if tag in seen:
            raise ValueError(f'Duplicate part id {tag!r}')
        if tag not in sizes:
            raise ValueError(f'{name} references unknown tag {tag!r}')
        seen.add(tag)
        length, width, height = sizes[tag]
        parts.append(ScenePart(
            id=tag, x=_number(part, 'x', name), y=_number(part, 'y', name),
            z=finite_number(pallet_top + height, f'{name}.top_z'),
            yaw=normalize_part_yaw(_number(part, 'yaw', name)),
            length=length, width=width, height=height,
        ))
    return CameraScene(camera, tuple(parts))


def load_camera_scene(path):
    """Load a plain scene YAML file; reject malformed YAML with ValueError."""
    try:
        data = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    except yaml.YAMLError as error:
        raise ValueError(f'Invalid scene YAML: {error}') from error
    return parse_camera_scene(data)
