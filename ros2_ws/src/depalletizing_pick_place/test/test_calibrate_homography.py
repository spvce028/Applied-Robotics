"""The calibration recovers a known pixel-to-millimetre homography."""

import numpy as np
import pytest
import yaml

from depalletizing_pick_place.tools.calibrate_homography import (
    calibrate,
    fit_homography,
    load_points,
    pixel_to_robot,
    residuals_mm,
)


KNOWN = np.array([
    [0.25, 0.02, 150.0],
    [-0.01, -0.20, -30.0],
    [0.0002, -0.0001, 1.0],
], dtype=np.float64)

PIXELS = (
    (80.0, 60.0),
    (600.0, 80.0),
    (100.0, 420.0),
    (640.0, 400.0),
    (320.0, 240.0),
    (200.0, 180.0),
    (450.0, 300.0),
)


def _robot_xy(u, v):
    return pixel_to_robot(KNOWN, u, v)


def _write_points(path, pixels, plane_height=20.9):
    points = []
    for u, v in pixels:
        x, y = _robot_xy(u, v)
        points.append({'u': u, 'v': v, 'x': x, 'y': y})
    path.write_text(
        yaml.safe_dump({'plane_height': plane_height, 'points': points}, sort_keys=False),
        encoding='utf-8',
    )


def test_known_homography_maps_a_held_out_pixel_to_millimetres(tmp_path):
    """A pixel that was not used for the fit still lands on the expected x/y."""
    points_path = tmp_path / 'points.yaml'
    _write_points(points_path, PIXELS[:6])
    _plane_height, points = load_points(points_path)
    matrix = fit_homography(points)

    u, v = PIXELS[6]
    expected_x, expected_y = _robot_xy(u, v)
    x, y = pixel_to_robot(matrix, u, v)

    assert x == pytest.approx(expected_x, abs=1e-4)
    assert y == pytest.approx(expected_y, abs=1e-4)
    assert max(residuals_mm(matrix, points)) < 1e-4


def test_calibration_file_keeps_the_plane_height_and_a_near_zero_residual(tmp_path):
    """The saved YAML is what the adapter loads, and the fit reports millimetres."""
    points_path = tmp_path / 'points.yaml'
    output_path = tmp_path / 'homography.yaml'
    _write_points(points_path, PIXELS[:6], plane_height=31.4)

    errors = calibrate(points_path, output_path)
    saved = yaml.safe_load(output_path.read_text(encoding='utf-8'))

    assert max(errors) < 1e-4
    assert saved['plane_height'] == pytest.approx(31.4)
    assert np.asarray(saved['homography']).shape == (3, 3)
    u, v = PIXELS[0]
    expected_x, expected_y = _robot_xy(u, v)
    x, y = pixel_to_robot(saved['homography'], u, v)
    assert x == pytest.approx(expected_x, abs=1e-4)
    assert y == pytest.approx(expected_y, abs=1e-4)


def test_fewer_than_six_points_is_rejected(tmp_path):
    points_path = tmp_path / 'points.yaml'
    _write_points(points_path, PIXELS[:5])

    with pytest.raises(ValueError, match='at least 6'):
        load_points(points_path)
