"""Exercise ideal detection snapshots and source freshness without ROS."""

from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest

from depalletizing_pick_place.camera.camera_detection import DetectionSource, validated_parts
from depalletizing_pick_place.camera.camera_scene import load_camera_scene


@pytest.fixture
def scene():
    """Use the shared current scene for realistic coordinate checks."""
    return load_camera_scene(Path(__file__).resolve().parents[1] / 'config/scene.yaml')


def test_static_scene_fields_and_stable_ids(scene):
    """Visible parts retain configured poses/dimensions and synthetic confidence."""
    source = DetectionSource(scene.camera)
    source.update(scene.parts, 10, 10)
    first = source.visible(10.1)
    second = source.visible(10.2)
    assert [part.id for part in first] == [part.id for part in scene.parts]
    assert first == second
    for part, configured in zip(first, scene.parts):
        assert part.confidence == 1.0
        for name in ('x', 'y', 'z', 'yaw', 'length', 'width', 'height'):
            assert getattr(part, name) == getattr(configured, name)


def test_filter_fov_but_not_robot_reachability_or_part_size(scene):
    """The detector filters visibility only; other areas own handling checks."""
    source = DetectionSource(scene.camera)
    outside = replace(scene.parts[0], id='outside', x=100000)
    large = replace(scene.parts[0], id='large', length=10000)
    source.update([outside, large], 1, 1)
    assert [p.id for p in source.visible(1)] == ['large']


def test_updates_replace_the_complete_scene_and_empty_is_observed(scene):
    """Removed/held parts stay absent; adding objects updates the next view."""
    source = DetectionSource(scene.camera)
    with pytest.raises(LookupError):
        source.visible(0)
    source.update(scene.parts, 1, 1)
    assert len(source.visible(1)) == 2
    source.update(scene.parts[1:], 2, 2)
    assert [p.id for p in source.visible(2)] == [scene.parts[1].id]
    source.update([], 3, 3)
    assert source.visible(3) == ()
    source.update(scene.parts, 4, 4)
    assert len(source.visible(4)) == 2


def test_snapshot_is_immutable_copy(scene):
    """Changes to incoming message objects cannot change a reserved snapshot."""
    part = SimpleNamespace(**vars(scene.parts[0]), confidence=0.8)
    source = DetectionSource(scene.camera)
    source.update([part], 1, 1)
    part.x = 99999
    assert source.visible(1)[0].x == scene.parts[0].x
    assert source.visible(1)[0].confidence == 0.8


def test_expiry_and_clock_reset_require_new_snapshot(scene):
    """Stale or future-dated state never becomes an empty valid observation."""
    source = DetectionSource(scene.camera, timeout=1)
    source.update(scene.parts, 10, 10)
    with pytest.raises(LookupError):
        source.visible(11.1)
    with pytest.raises(LookupError):
        source.visible(10.1)
    source.update(scene.parts, 20, 20)
    with pytest.raises(LookupError):
        source.visible(19)


@pytest.mark.parametrize('stamp, now', [(0, 3), (4, 3), (float('nan'), 3)])
def test_invalid_update_invalidates_old_snapshot(scene, stamp, now):
    """Do not keep serving old parts after an invalid update."""
    source = DetectionSource(scene.camera)
    source.update(scene.parts, 1, 1)
    with pytest.raises(ValueError):
        source.update(scene.parts, stamp, now)
    with pytest.raises(LookupError):
        source.visible(1.5)


@pytest.mark.parametrize('field, value', [
    ('id', ''), ('x', float('nan')), ('height', -1), ('width', 999),
    ('yaw', True), ('confidence', 2), ('confidence', float('inf')),
])
def test_invalid_fields(scene, field, value):
    """Reject invalid scene snapshots rather than manufacturing detections."""
    part = dict(vars(scene.parts[0]), confidence=1.0)
    part[field] = value
    with pytest.raises(ValueError):
        validated_parts([SimpleNamespace(**part)])


def test_duplicate_ids_and_heading_normalization(scene):
    """IDs are unique and object headings use the existing normalization."""
    with pytest.raises(ValueError, match='Duplicate'):
        validated_parts([scene.parts[0], scene.parts[0]])
    assert validated_parts([replace(scene.parts[0], yaw=200)])[0].yaw == 20


@pytest.mark.parametrize('timeout', [0, -1, True, float('inf')])
def test_bad_timeout(scene, timeout):
    """Source expiry needs a positive finite duration."""
    with pytest.raises(ValueError):
        DetectionSource(scene.camera, timeout=timeout)
