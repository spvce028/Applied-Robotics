"""Map explicit scene geometry to the existing main-node parameters."""

from collections.abc import Mapping
from pathlib import Path

import yaml

from depalletizing_interfaces.units import normalize_deg
from depalletizing_pick_place.camera.camera_geometry import finite_number
from depalletizing_pick_place.camera.camera_scene import parse_camera_scene


def _mapping(data, name):
    value = data.get(name)
    if not isinstance(value, Mapping):
        raise ValueError(f'{name} must be a mapping')
    return value


def _number(data, name, section, positive=False):
    value = finite_number(data.get(name), f'{section}.{name}')
    if positive and value <= 0:
        raise ValueError(f'{section}.{name} must be greater than zero')
    return value


def scene_parameters(data):
    """
    Return placement overrides without changing motion or workflow algorithms.

    The tool reference point is displaced from the slot centre by an explicit
    tool_offset_base vector expressed in base_link, in mm. Slot tilt describes
    the inclined face; it is not the tool yaw and does not tilt the DOBOT tool.
    """
    if not isinstance(data, Mapping):
        raise ValueError('scene must be a mapping')
    parse_camera_scene(data)
    shredder = _mapping(data, 'shredder')
    gripper = _mapping(data, 'gripper')
    placement = _mapping(data, 'placement')
    offset = _mapping(placement, 'tool_offset_base')
    centre = {axis: _number(shredder, axis, 'shredder') for axis in 'xyz'}
    centre['z'] = finite_number(
        centre['z'] + _number(shredder, 'height', 'shredder', positive=True),
        'shredder.slot_centre_z',
    )
    tool = {axis: finite_number(
        centre[axis] + _number(offset, axis, 'placement.tool_offset_base'),
        f'placement.tool_{axis}',
    ) for axis in 'xyz'}
    yaw = normalize_deg(_number(shredder, 'yaw', 'shredder'))
    length = _number(shredder, 'slot_length', 'shredder', positive=True)
    width = _number(shredder, 'slot_width', 'shredder', positive=True)
    if length < width:
        raise ValueError('shredder.slot_length must be at least slot_width')
    tilt = _number(shredder, 'slot_tilt', 'shredder')
    if not 0 <= tilt <= 90:
        raise ValueError('shredder.slot_tilt must be within [0, 90] degrees')
    opening = _number(gripper, 'max_opening', 'gripper', positive=True)
    return {
        'place_x': tool['x'], 'place_y': tool['y'], 'place_z': tool['z'],
        'place_r': yaw, 'slot_yaw': yaw, 'slot_length': length, 'slot_width': width,
        'gripper_max_opening': opening,
    }


def load_scene_parameters(path):
    """Validate the common scene file and return the main-node geometry overrides."""
    path = Path(path).expanduser().resolve()
    try:
        data = yaml.safe_load(path.read_text(encoding='utf-8'))
    except (OSError, yaml.YAMLError) as error:
        raise ValueError(f'Cannot read scene_file {path}: {error}') from error
    return scene_parameters(data)


def load_m4_parameters(config_path, scene_path):
    """
    Merge the named main-node configuration before passing it to ROS launch.

    Remove the fixed M3 route so the existing node uses its empty default.
    An empty YAML array in a later ROS parameter file does not erase an
    earlier nonempty array on Humble.
    """
    path = Path(config_path).expanduser().resolve()
    try:
        data = yaml.safe_load(path.read_text(encoding='utf-8'))
    except (OSError, yaml.YAMLError) as error:
        raise ValueError(f'Cannot read config {path}: {error}') from error
    if not isinstance(data, Mapping):
        raise ValueError('config must be a mapping')
    node = _mapping(data, 'depalletizing_main_node')
    parameters = dict(_mapping(node, 'ros__parameters'))
    parameters.pop('transport_waypoints', None)
    parameters.update(load_scene_parameters(scene_path))
    return parameters


def validate_m4_modes(simulation, camera, scene_source):
    """Reject unsupported source combinations before launching any runtime nodes."""
    if camera != 'sim':
        raise ValueError('camera:=real is unavailable: the real detector is not implemented')
    if not simulation:
        raise ValueError(
            'M4 currently supports simulation:=true only; hardware integration is pending')
    if scene_source not in ('yaml', 'topic'):
        raise ValueError('scene_source must be yaml or topic')
