"""Check the shared scene-to-workflow contract without ROS or hardware."""

from copy import deepcopy
from pathlib import Path

import pytest
import yaml

from depalletizing_pick_place.integration.scene_config import (
    load_m4_parameters, load_scene_parameters, scene_parameters, validate_m4_modes,
)


ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def scene_data():
    """Return an independent copy of the complete shared scene."""
    return yaml.safe_load((ROOT / 'config/scene.yaml').read_text())


def test_default_scene_maps_slot_centre_and_gripper_limits(scene_data):
    """Use shared geometry rather than unrelated M3 place coordinates."""
    assert scene_parameters(scene_data) == {
        'place_x': 153.3, 'place_y': -146.9, 'place_z': 80.0,
        'place_r': 0.0, 'slot_yaw': 0.0, 'slot_length': 74.0, 'slot_width': 33.0,
        'gripper_max_opening': 27.5,
    }


def test_m4_merge_removes_legacy_route_and_preserves_control_settings(tmp_path):
    """Drop the inherited route before ROS parses files, preserving all other settings."""
    source = ROOT / 'config/simulation.yaml'
    data = yaml.safe_load(source.read_text())
    original = deepcopy(data['depalletizing_main_node']['ros__parameters'])
    data['depalletizing_main_node']['ros__parameters']['workspace_x_max'] = 249.0
    config = tmp_path / 'motion settings.yaml'
    config.write_text(yaml.safe_dump(data))
    before = config.read_text()
    values = load_m4_parameters(config, ROOT / 'config/scene.yaml')
    assert 'transport_waypoints' not in values
    assert values['workspace_x_max'] == 249.0
    for name in ('velocity_ratio', 'acceleration_ratio', 'movement_timeout',
                 'gripper_service_name', 'keep_compressor_running', 'pick_x'):
        assert values[name] == original[name]
        assert type(values[name]) is type(original[name])
    assert values['place_x'] == 153.3
    assert values['place_z'] == 80.0
    assert config.read_text() == before
    assert yaml.safe_load(source.read_text())['depalletizing_main_node'][
        'ros__parameters']['transport_waypoints'] == original['transport_waypoints']


@pytest.mark.parametrize('route', [None, []])
def test_m4_merge_accepts_absent_or_empty_legacy_route(tmp_path, route):
    """Use the main-node empty default for configurations without a fixed route."""
    parameters = {'velocity_ratio': 0.2}
    if route is not None:
        parameters['transport_waypoints'] = route
    path = tmp_path / 'motion.yaml'
    path.write_text(yaml.safe_dump({'depalletizing_main_node': {
        'ros__parameters': parameters}}))
    assert 'transport_waypoints' not in load_m4_parameters(path, ROOT / 'config/scene.yaml')


@pytest.mark.parametrize('content', [
    '[invalid:', '- wrong-root', '{}',
    'depalletizing_main_node: {}',
    'depalletizing_main_node:\n  ros__parameters: []',
])
def test_m4_merge_rejects_bad_motion_config(tmp_path, content):
    """Reject malformed or wrongly scoped motion settings before starting the graph."""
    path = tmp_path / 'motion.yaml'
    path.write_text(content)
    with pytest.raises(ValueError):
        load_m4_parameters(path, ROOT / 'config/scene.yaml')


def test_m4_merge_reports_missing_motion_file(tmp_path):
    """Expose the missing motion configuration path in the launch-facing error."""
    with pytest.raises(ValueError, match='Cannot read config'):
        load_m4_parameters(tmp_path / 'missing.yaml', ROOT / 'config/scene.yaml')


def test_explicit_offset_is_expressed_in_base_frame_and_not_rotated(scene_data):
    """Keep the calibrated tool reference point distinct from the slot centre."""
    scene_data['shredder'].update(x=170.0, y=-120.0, z=5.0, height=75.0, yaw=30.0)
    scene_data['placement']['tool_offset_base'] = {'x': 2.0, 'y': -3.0, 'z': 10.0}
    values = scene_parameters(scene_data)
    assert (values['place_x'], values['place_y'], values['place_z']) == (172.0, -123.0, 90.0)
    assert values['place_r'] == values['slot_yaw'] == 30.0


def test_inclined_face_does_not_become_tool_yaw(scene_data):
    """Treat slot inclination and its long-side heading as separate quantities."""
    scene_data['shredder']['yaw'] = 200.0
    original = scene_parameters(scene_data)
    assert original['slot_yaw'] == original['place_r'] == -160.0
    scene_data['shredder']['slot_tilt'] = 20.0
    assert scene_parameters(scene_data) == original


def test_mapping_does_not_mutate_scene_or_override_motion_settings(scene_data):
    """Limit integration overrides to geometry while preserving caller-owned data."""
    before = deepcopy(scene_data)
    values = scene_parameters(scene_data)
    assert scene_data == before
    assert not {'pick_x', 'pick_y', 'pick_z', 'pick_r', 'transport_waypoints',
                'velocity_ratio', 'acceleration_ratio', 'movement_timeout'} & set(values)
    assert all(type(value) is float for value in values.values())


@pytest.mark.parametrize('section, field', [
    ('shredder', 'x'), ('shredder', 'y'), ('shredder', 'z'),
    ('shredder', 'height'), ('shredder', 'yaw'), ('shredder', 'slot_tilt'),
    ('shredder', 'slot_length'), ('shredder', 'slot_width'), ('gripper', 'max_opening'),
])
@pytest.mark.parametrize('invalid', [True, '10', float('nan'), float('inf'), None])
def test_invalid_shared_geometry_is_rejected(scene_data, section, field, invalid):
    """Reject malformed geometry before it can override main-node parameters."""
    scene_data[section][field] = invalid
    with pytest.raises(ValueError):
        scene_parameters(scene_data)


@pytest.mark.parametrize('section, field', [
    ('shredder', 'height'), ('shredder', 'slot_length'),
    ('shredder', 'slot_width'), ('gripper', 'max_opening'),
])
@pytest.mark.parametrize('invalid', [0.0, -1.0])
def test_nonpositive_sizes_are_rejected(scene_data, section, field, invalid):
    """Require usable positive slot dimensions, height and gripper opening."""
    scene_data[section][field] = invalid
    with pytest.raises(ValueError):
        scene_parameters(scene_data)


@pytest.mark.parametrize('invalid', [-1.0, 91.0])
def test_invalid_inclination_is_rejected(scene_data, invalid):
    """Keep the documented inclined face within zero to ninety degrees."""
    scene_data['shredder']['slot_tilt'] = invalid
    with pytest.raises(ValueError, match='slot_tilt'):
        scene_parameters(scene_data)


@pytest.mark.parametrize('axis', list('xyz'))
def test_tool_offset_must_be_explicit_and_finite(scene_data, axis):
    """Reject incomplete offsets rather than silently assuming a grasp calibration."""
    del scene_data['placement']['tool_offset_base'][axis]
    with pytest.raises(ValueError, match='placement.tool_offset_base'):
        scene_parameters(scene_data)


def test_missing_tool_offset_section_is_rejected(scene_data):
    """Require the simulation or measured tool-offset assumption to be stated."""
    del scene_data['placement']
    with pytest.raises(ValueError, match='placement'):
        scene_parameters(scene_data)


def test_reversed_slot_dimensions_are_rejected(scene_data):
    """Keep the long and short opening sides consistently named."""
    scene_data['shredder']['slot_width'] = scene_data['shredder']['slot_length'] + 1
    with pytest.raises(ValueError, match='slot_length'):
        scene_parameters(scene_data)


def test_sum_overflow_is_rejected(scene_data):
    """Reject a non-finite computed drop height even when individual values are finite."""
    scene_data['shredder'].update(z=1e308, height=1e308)
    with pytest.raises(ValueError, match='slot_centre_z'):
        scene_parameters(scene_data)


def test_loader_handles_paths_with_spaces(tmp_path, scene_data):
    """Load a shared scene outside the package without relying on the working directory."""
    path = tmp_path / 'shared scene.yaml'
    path.write_text(yaml.safe_dump(scene_data))
    assert load_scene_parameters(path) == scene_parameters(scene_data)


@pytest.mark.parametrize('content', ['[invalid:', '- not-a-scene', ''])
def test_bad_yaml_is_rejected(tmp_path, content):
    """Report malformed YAML and wrong root types as configuration failures."""
    path = tmp_path / 'bad.yaml'
    path.write_text(content)
    with pytest.raises(ValueError):
        load_scene_parameters(path)


def test_missing_scene_file_is_rejected(tmp_path):
    """Expose the missing scene path in the launch-facing error."""
    with pytest.raises(ValueError, match='Cannot read scene_file'):
        load_scene_parameters(tmp_path / 'missing.yaml')


@pytest.mark.parametrize('source', ['yaml', 'topic'])
def test_supported_m4_simulation_sources(source):
    """Allow the static preview and the future scene owner's topic interface."""
    validate_m4_modes(True, 'sim', source)


@pytest.mark.parametrize('simulation, camera, source, message', [
    (True, 'real', 'yaml', 'real detector'),
    (False, 'real', 'yaml', 'real detector'),
    (False, 'sim', 'yaml', 'hardware integration'),
    (True, 'sim', 'other', 'scene_source'),
])
def test_unsupported_m4_modes_fail_explicitly(simulation, camera, source, message):
    """Avoid silent source substitution or simulated perception driving hardware."""
    with pytest.raises(ValueError, match=message):
        validate_m4_modes(simulation, camera, source)
