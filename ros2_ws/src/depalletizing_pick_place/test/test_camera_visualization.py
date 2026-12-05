"""Test marker geometry/lifecycle separately from ROS message transport."""

from dataclasses import replace
import math
from pathlib import Path

import pytest

from depalletizing_pick_place.camera.camera_geometry import is_point_visible
from depalletizing_pick_place.visualization.camera_markers import (
    DetectionMarkers, camera_markers, camera_quaternion,
)
from depalletizing_pick_place.camera.camera_scene import load_camera_scene


@pytest.fixture
def scene():
    """Load current camera and part dimensions."""
    return load_camera_scene(Path(__file__).resolve().parents[1] / 'config/scene.yaml')


def test_box_is_centred_below_top_and_scaled_in_metres(scene):
    """A detection top-face z is not a box-centre z."""
    part = scene.parts[0]
    box, label, arrow = DetectionMarkers().update([part])
    assert box.position == pytest.approx((part.x / 1000, part.y / 1000,
                                         (part.z - part.height / 2) / 1000))
    assert box.scale == pytest.approx((part.length / 1000, part.width / 1000,
                                      part.height / 1000))
    assert label.text == part.id
    assert label.position[2] > part.z / 1000
    assert arrow.position[2] > part.z / 1000
    assert box.orientation == arrow.orientation
    assert 2 * math.atan2(box.orientation[2], box.orientation[3]) == pytest.approx(
        math.radians(part.yaw))


def test_ids_are_stable_across_order_changes_and_removed_explicitly(scene):
    """Reordering observations cannot swap identities; empty views clear them."""
    model = DetectionMarkers()
    initial = model.update(scene.parts)
    ids = {spec.text: spec.id for spec in initial if spec.kind == 'text'}
    reordered = model.update(reversed(scene.parts))
    assert {spec.text: spec.id for spec in reordered if spec.kind == 'text'} == ids
    removed = model.update(scene.parts[1:])
    deleted = [spec for spec in removed if spec.action == 'delete']
    assert len(deleted) == 3
    assert {spec.id for spec in deleted} == {ids[scene.parts[0].id]}
    assert len(model.update([])) == 3
    assert model.update([]) == ()


def test_invalid_marker_snapshot_does_not_partially_change_state(scene):
    """Validate complete messages before changing displayed IDs."""
    model = DetectionMarkers()
    initial = model.update(scene.parts)
    with pytest.raises(ValueError):
        model.update([replace(scene.parts[0], id='new'),
                      replace(scene.parts[1], height=-1)])
    assert model.update(scene.parts) == initial


def test_frustum_uses_the_same_angular_limits(scene):
    """Display edges agree with visibility, not with a separate mesh model."""
    camera = replace(scene.camera, x=0, y=0, z=0, roll=0, pitch=0, yaw=0)
    body, frustum = camera_markers(camera, 400)
    assert body.scale == (0.03, 0.025, 0.02)
    assert frustum.kind == 'line_list'
    assert len(frustum.points) == 16
    for point in frustum.points:
        if point != (0, 0, 0):
            assert is_point_visible(tuple(v * 1000 for v in point), camera)
    assert max(point[0] for point in frustum.points) == pytest.approx(0.4)


def test_camera_quaternion_matches_downward_axis(scene):
    """Rotate local +X with the quaternion and compare its expected direction."""
    x, y, z, w = camera_quaternion(scene.camera)
    assert x*x + y*y + z*z + w*w == pytest.approx(1)
    forward = (1 - 2*(y*y + z*z), 2*(x*y + z*w), 2*(x*z - y*w))
    assert forward == pytest.approx((0, 0, -1), abs=1e-12)


@pytest.mark.parametrize('depth', [0, -1, True, float('nan')])
def test_bad_display_depth(scene, depth):
    """Reject invalid display geometry."""
    with pytest.raises(ValueError):
        camera_markers(scene.camera, depth)
