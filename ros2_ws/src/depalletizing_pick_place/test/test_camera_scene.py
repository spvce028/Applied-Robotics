"""Validate the existing scene format and top-face detection geometry."""

import copy
from dataclasses import FrozenInstanceError
from pathlib import Path

import pytest
import yaml

from depalletizing_pick_place.camera.camera_geometry import is_point_visible
from depalletizing_pick_place.camera.camera_scene import load_camera_scene, parse_camera_scene


SCENE = Path(__file__).resolve().parents[1] / 'config' / 'scene.yaml'


@pytest.fixture
def data():
    """Use a controlled scene so tests do not depend on later lab measurements."""
    return {
        'camera': dict(x=0, y=0, z=400, roll=0, pitch=90, yaw=0,
                       fov_h=69, fov_v=42),
        'pallet': dict(z=5, height=10),
        'parts_by_tag': {'3': dict(length=48, width=16, height=21)},
        'parts': [dict(tag='3', x=0, y=0, yaw=200)],
    }


def test_scene_top_height_dimensions_and_yaw(data):
    """Report the top face, preserve dimensions and normalize only object yaw."""
    before = copy.deepcopy(data)
    scene = parse_camera_scene(data)
    part = scene.parts[0]
    assert (part.id, part.x, part.y, part.z, part.yaw) == ('3', 0, 0, 36, 20)
    assert (part.length, part.width, part.height) == (48, 16, 21)
    assert data == before
    with pytest.raises(FrozenInstanceError):
        part.x = 1


def test_shipped_scene_is_visible_and_uses_its_configured_dimensions():
    """The actual scene integrates with the geometry using its current values."""
    raw = yaml.safe_load(SCENE.read_text())
    scene = load_camera_scene(SCENE)
    assert len(scene.parts) == len(raw['parts'])
    for actual, source in zip(scene.parts, raw['parts']):
        size = raw['parts_by_tag'][source['tag']]
        assert actual.id == source['tag']
        assert actual.z == pytest.approx(
            raw['pallet']['z'] + raw['pallet']['height'] + size['height'])
        assert is_point_visible((actual.x, actual.y, actual.z), scene.camera)


def test_empty_scene(data):
    """An observed scene can contain no objects."""
    data['parts'] = []
    assert parse_camera_scene(data).parts == ()


@pytest.mark.parametrize('bad', [None, [], 'scene'])
def test_invalid_root(bad):
    """Reject non-mapping YAML roots."""
    with pytest.raises(ValueError, match='scene'):
        parse_camera_scene(bad)


@pytest.mark.parametrize('field', ['camera', 'pallet', 'parts_by_tag', 'parts'])
def test_missing_sections(data, field):
    """Missing required sections are configuration errors, not an empty view."""
    del data[field]
    with pytest.raises(ValueError):
        parse_camera_scene(data)


@pytest.mark.parametrize('field, value', [
    ('x', float('nan')), ('y', True), ('yaw', float('inf')), ('tag', ''),
    ('tag', 3), ('tag', 'unknown'),
])
def test_invalid_part(data, field, value):
    """Reject malformed identities and poses."""
    data['parts'][0][field] = value
    with pytest.raises(ValueError):
        parse_camera_scene(data)


def test_duplicate_id(data):
    """Two instances cannot share a detection id."""
    data['parts'].append(dict(data['parts'][0]))
    with pytest.raises(ValueError, match='Duplicate'):
        parse_camera_scene(data)


@pytest.mark.parametrize('field, value', [
    ('length', 0), ('width', -1), ('height', float('nan')),
    ('height', True), ('length', 1),
])
def test_invalid_dimensions(data, field, value):
    """Sizes must be finite and positive, with length at least width."""
    data['parts_by_tag']['3'][field] = value
    with pytest.raises(ValueError):
        parse_camera_scene(data)


def test_missing_dimension(data):
    """Report incomplete catalog rows clearly."""
    del data['parts_by_tag']['3']['height']
    with pytest.raises(ValueError, match='height'):
        parse_camera_scene(data)


def test_invalid_pallet(data):
    """Pallet height contributes to detection z and must be valid."""
    data['pallet']['height'] = -1
    with pytest.raises(ValueError, match='pallet.height'):
        parse_camera_scene(data)


def test_malformed_yaml(tmp_path):
    """Invalid YAML must not be interpreted as no objects."""
    file = tmp_path / 'scene.yaml'
    file.write_text('camera: [')
    with pytest.raises(ValueError, match='Invalid scene YAML'):
        load_camera_scene(file)
