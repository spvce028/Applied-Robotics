"""Exercise camera axes, rotation and FOV without ROS."""

from dataclasses import replace
import math

import pytest

from depalletizing_pick_place.camera.camera_geometry import (
    CameraModel, is_point_visible, world_to_camera,
)


@pytest.fixture
def camera():
    """Camera looking along base_link +X with a 90 by 60 degree FOV."""
    return CameraModel(0, 0, 0, 0, 0, 0, 90, 60)


@pytest.mark.parametrize('point, expected', [
    ((100, 0, 0), True), ((-100, 0, 0), False), ((0, 0, 0), False),
    ((0, 10, 0), False), ((100, 101, 0), False), ((100, -101, 0), False),
    ((100, 0, 60), False), ((100, 0, -60), False),
    ((100, 100, 0), True), ((100, -100, 0), True),
])
def test_visibility(camera, point, expected):
    """Separate forward, behind-camera, edge and outside-FOV points."""
    assert is_point_visible(point, camera) is expected


def test_vertical_edges(camera):
    """Include exact vertical edges without including points beyond them."""
    edge = 100 * math.tan(math.pi / 6)
    for sign in (-1, 1):
        assert is_point_visible((100, 0, sign * edge), camera)
        assert not is_point_visible((100, 0, sign * (edge + 0.01)), camera)


def test_translation(camera):
    """Subtract the camera origin before visibility testing."""
    translated = replace(camera, x=10, y=20, z=30)
    assert world_to_camera((110, 20, 30), translated) == (100, 0, 0)


def test_yaw(camera):
    """A 90-degree yaw turns the viewing direction toward base_link +Y."""
    turned = replace(camera, yaw=90)
    assert world_to_camera((0, 100, 0), turned) == pytest.approx((100, 0, 0))
    assert is_point_visible((0, 100, 0), turned)
    assert not is_point_visible((0, -100, 0), turned)


def test_pitch_down(camera):
    """The scene's +90-degree pitch looks vertically down, not up."""
    down = replace(camera, z=400, pitch=90)
    assert world_to_camera((0, 0, 30), down) == pytest.approx((370, 0, 0))
    assert is_point_visible((0, 0, 30), down)
    assert not is_point_visible((0, 0, 450), down)


def test_roll_swaps_horizontal_and_vertical_constraints(camera):
    """Rotation about the viewing axis exchanges left/up components."""
    rolled = replace(camera, roll=90)
    assert world_to_camera((100, 80, 0), rolled) == pytest.approx((100, 0, -80))
    assert is_point_visible((100, 80, 0), camera)
    assert not is_point_visible((100, 80, 0), rolled)


def test_combined_rotation(camera):
    """Invert a nontrivial Rz Ry Rx transform, independently calculated."""
    turned = replace(camera, x=10, y=20, z=30, roll=30, pitch=40, yaw=50)
    # Reference: Rz(50) Ry(40) Rx(30) applied to (100, 10, 20), plus origin.
    assert world_to_camera(
        (69.4889888619835, 88.81194148080027, -17.18025978968027), turned,
    ) == pytest.approx((100, 10, 20))


@pytest.mark.parametrize('field, value', [
    ('x', float('nan')), ('z', float('inf')), ('roll', True), ('yaw', '90'),
    ('fov_h', 0), ('fov_h', 180), ('fov_v', -1), ('fov_v', 181),
])
def test_invalid_camera(camera, field, value):
    """Reject invalid camera settings before geometric calculations."""
    with pytest.raises(ValueError):
        replace(camera, **{field: value})


@pytest.mark.parametrize('point', [
    (1, 2), (1, 2, 3, 4), (True, 0, 0), (1, float('nan'), 0),
])
def test_invalid_points(camera, point):
    """Reject malformed or non-finite points."""
    with pytest.raises(ValueError):
        world_to_camera(point, camera)
