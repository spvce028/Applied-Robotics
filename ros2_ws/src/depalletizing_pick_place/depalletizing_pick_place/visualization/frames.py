"""Configure the robot coordinate frame relative to the DOBOT model base."""

import math

from depalletizing_interfaces.units import deg_to_rad, mm_to_m


def base_frame_launch_arguments():
    """Declare the same frame settings in legacy and combined M4 launches."""
    from launch.actions import DeclareLaunchArgument

    arguments = [DeclareLaunchArgument(
        'publish_base_tf', default_value='true', choices=['true', 'false'],
        description='Own magician_base_link -> base_link; disable for an external owner',
    )]
    for axis in 'xyz':
        arguments.append(DeclareLaunchArgument(
            f'base_offset_{axis}_mm', default_value='0.0',
            description=f'Robot origin {axis.upper()} in the model base frame, millimetres',
        ))
    for angle in ('roll', 'pitch', 'yaw'):
        arguments.append(DeclareLaunchArgument(
            f'base_offset_{angle}_deg', default_value='0.0',
            description=f'Robot frame {angle} relative to the model base, degrees',
        ))
    return arguments


def base_frame_arguments(
    *, x_mm=0.0, y_mm=0.0, z_mm=0.0,
    roll_deg=0.0, pitch_deg=0.0, yaw_deg=0.0,
):
    """
    Return static TF arguments for magician_base_link -> base_link.

    The offset describes the robot coordinate origin expressed in the model's
    base frame. Accept numeric launch strings in mm/degrees and convert only
    at the standard TF boundary. Identity defaults preserve the existing
    launch behavior; they are not a measured camera/robot calibration.
    """
    values = {}
    for name, value in (
        ('x_mm', x_mm), ('y_mm', y_mm), ('z_mm', z_mm),
        ('roll_deg', roll_deg), ('pitch_deg', pitch_deg), ('yaw_deg', yaw_deg),
    ):
        try:
            if isinstance(value, bool):
                raise ValueError
            number = float(value)
            if not math.isfinite(number):
                raise ValueError
        except (TypeError, ValueError, OverflowError) as error:
            raise ValueError(f'base_offset_{name} must be a finite number') from error
        values[name] = number

    return [
        '--x', str(mm_to_m(values['x_mm'])),
        '--y', str(mm_to_m(values['y_mm'])),
        '--z', str(mm_to_m(values['z_mm'])),
        '--roll', str(deg_to_rad(values['roll_deg'])),
        '--pitch', str(deg_to_rad(values['pitch_deg'])),
        '--yaw', str(deg_to_rad(values['yaw_deg'])),
        '--frame-id', 'magician_base_link',
        '--child-frame-id', 'base_link',
    ]
