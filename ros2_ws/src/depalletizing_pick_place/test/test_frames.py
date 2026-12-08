"""Check frame direction, unit conversion and malformed launch offsets."""

import math

import pytest

from depalletizing_pick_place.visualization.frames import base_frame_arguments


def test_default_transform_preserves_identity_and_frame_direction():
    """Express the native robot frame as a child of the model base frame."""
    arguments = base_frame_arguments()
    values = dict(zip(arguments[::2], arguments[1::2]))
    assert values['--frame-id'] == 'magician_base_link'
    assert values['--child-frame-id'] == 'base_link'
    for flag in ('--x', '--y', '--z', '--roll', '--pitch', '--yaw'):
        assert float(values[flag]) == 0.0


def test_configured_transform_converts_every_axis_at_the_tf_boundary():
    """Preserve signs and use metres/radians in named static publisher flags."""
    arguments = base_frame_arguments(
        x_mm='125', y_mm='-250', z_mm='37.5',
        roll_deg='90', pitch_deg='-30', yaw_deg='180',
    )
    values = dict(zip(arguments[::2], arguments[1::2]))
    for flag, expected in (
        ('--x', 0.125), ('--y', -0.25), ('--z', 0.0375),
        ('--roll', math.pi / 2), ('--pitch', -math.pi / 6), ('--yaw', math.pi),
    ):
        assert float(values[flag]) == pytest.approx(expected)


@pytest.mark.parametrize('field', [
    'x_mm', 'y_mm', 'z_mm', 'roll_deg', 'pitch_deg', 'yaw_deg',
])
@pytest.mark.parametrize('invalid', ['nan', 'inf', '-inf', '1e999', 'bad', '', None, True])
def test_invalid_offset_is_rejected_before_launching_a_publisher(field, invalid):
    """Reject non-finite, missing, nonnumeric and boolean values on every axis."""
    with pytest.raises(ValueError, match=f'base_offset_{field}'):
        base_frame_arguments(**{field: invalid})
