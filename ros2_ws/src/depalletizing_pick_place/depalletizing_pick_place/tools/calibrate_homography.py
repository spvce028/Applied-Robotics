"""Fit a pixel-to-robot homography from measured tag centres.

The camera looks at the belt at an angle. One 3x3 matrix maps a tag centre
in pixels (the ``centre`` field of ``/detections``) to robot x/y in mm
(the gripper tip on that same point, from ``/dobot_pose_raw``). The part
tops share one plane, so the height is stored beside the matrix: belt
surface plus part height.

Point file::

    plane_height: 20.9
    points:
      - {u: 320, v: 240, x: 210.0, y: -20.0}

``u`` and ``v`` are pixels. ``x`` and ``y`` are millimetres. Use 6 to 8
points spread across the pick zone, including the edges.

    python calibrate_homography.py points.yaml -o homography.yaml
"""

import argparse
import math
from pathlib import Path
import sys

import cv2
import numpy as np
import yaml


def _finite_number(value):
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(value)
    )


def load_points(path):
    """Return ``(plane_height, [(u, v, x, y), ...])`` from a measurement file."""
    data = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    if not isinstance(data, dict):
        raise ValueError('The point file must be a YAML mapping.')
    plane_height = data.get('plane_height')
    if not _finite_number(plane_height):
        raise ValueError('plane_height must be a finite number of millimetres.')
    raw_points = data.get('points')
    if not isinstance(raw_points, list):
        raise ValueError('points must be a list of u, v, x, y measurements.')
    points = []
    for index, point in enumerate(raw_points, start=1):
        if not isinstance(point, dict):
            raise ValueError(f'Point {index} must contain u, v, x and y.')
        try:
            values = tuple(point[key] for key in ('u', 'v', 'x', 'y'))
        except KeyError as error:
            raise ValueError(f'Point {index} must contain u, v, x and y.') from error
        if not all(_finite_number(value) for value in values):
            raise ValueError(f'Point {index} must contain finite u, v, x and y.')
        points.append(tuple(float(value) for value in values))
    if len(points) < 6:
        raise ValueError('Need at least 6 point pairs, spread across the pick zone.')
    return float(plane_height), points


def fit_homography(points):
    """Return the 3x3 matrix that maps pixel (u, v) to robot (x, y) in mm."""
    if len(points) < 6:
        raise ValueError('Need at least 6 point pairs, spread across the pick zone.')
    pixels = np.array([[u, v] for u, v, _x, _y in points], dtype=np.float64)
    robot = np.array([[x, y] for _u, _v, x, y in points], dtype=np.float64)
    matrix, _mask = cv2.findHomography(pixels, robot, method=0)
    if matrix is None:
        raise ValueError(
            'Could not fit a homography. Spread the points across the pick zone.'
        )
    return matrix


def pixel_to_robot(matrix, u, v):
    """Map one tag-centre pixel to robot x/y in millimetres."""
    mapped = np.asarray(matrix, dtype=np.float64) @ np.array([float(u), float(v), 1.0])
    if not np.isfinite(mapped).all() or mapped[2] == 0.0:
        raise ValueError('Homography did not produce a robot position.')
    return float(mapped[0] / mapped[2]), float(mapped[1] / mapped[2])


def residuals_mm(matrix, points):
    """Return the distance in mm between each measured point and the fit."""
    errors = []
    for u, v, x, y in points:
        predicted_x, predicted_y = pixel_to_robot(matrix, u, v)
        errors.append(math.hypot(predicted_x - x, predicted_y - y))
    return errors


def save_calibration(path, matrix, plane_height):
    """Write the matrix and the part-top height for the detection adapter."""
    rows = [
        [float(value) for value in row]
        for row in np.asarray(matrix, dtype=np.float64)
    ]
    text = (
        '# Tag centre in pixels to robot x/y in mm, base_link.\n'
        '# plane_height is the part top: belt surface plus part height.\n'
        + yaml.safe_dump(
            {'plane_height': float(plane_height), 'homography': rows},
            sort_keys=False,
        )
    )
    Path(path).write_text(text, encoding='utf-8')


def calibrate(points_path, output_path):
    """Fit the point file, print each residual, and save the calibration."""
    plane_height, points = load_points(points_path)
    matrix = fit_homography(points)
    errors = residuals_mm(matrix, points)
    for index, error in enumerate(errors, start=1):
        print(f'point {index}: {error:.3f} mm')
    print(f'max residual: {max(errors):.3f} mm')
    save_calibration(output_path, matrix, plane_height)
    print(f'wrote {output_path}')
    return errors


def main(argv=None):
    """Read a measurement file and write the homography YAML."""
    parser = argparse.ArgumentParser(
        description='Fit a pixel-to-robot homography from measured tag centres.',
    )
    parser.add_argument(
        'points',
        type=Path,
        help='YAML file with plane_height and 6 or more u, v, x, y points',
    )
    parser.add_argument(
        '-o', '--output',
        type=Path,
        required=True,
        help='Calibration YAML to write',
    )
    args = parser.parse_args(argv)
    try:
        calibrate(args.points, args.output)
    except (OSError, ValueError, yaml.YAMLError) as error:
        print(error, file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
