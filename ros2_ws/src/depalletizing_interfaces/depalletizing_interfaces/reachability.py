"""
Check that poses are reachable before any goal is sent to the DOBOT.

The checks mirror the target check of the DOBOT driver
(``trajectory_validator_server.py`` in jkaniuka/magician_ros2):

* J1 = atan2(y, x).
* J2 and J3 come from the driver's inverse kinematics
  (``dobot_inv_kin.calc_inv_kin``).
* J4 = r - J1. The driver shifts the J4 bounds by J1 and does not
  normalise the angle, so neither does this module.
* All limits are open intervals: a value exactly on a limit is rejected.
* Once J2 exceeds 40 degrees, the J3 minimum rises by (J2 - 40).

Angles are in degrees, positions in millimetres, in ``base_link``.
"""

from dataclasses import dataclass
import math

from .errors import ERROR_OUT_OF_WORKSPACE, ERROR_WORKFLOW_ERROR
from .models import OperationResult, RobotPose


REAR_ARM_MM = 135.0
FOREARM_MM = 147.0


@dataclass(frozen=True)
class JointLimits:
    """Open joint intervals in degrees, defaults as in the DOBOT driver."""

    j1: tuple = (-125.0, 125.0)
    j2: tuple = (-5.0, 90.0)
    j3: tuple = (-15.0, 70.0)
    j4: tuple = (-150.0, 150.0)
    j3_coupling_from_j2: float = 40.0


DEFAULT_LIMITS = JointLimits()


@dataclass(frozen=True)
class JointAngles:
    """
    Joint angles in degrees.

    j2 is the rear arm's tilt from vertical, j3 the forearm's angle below
    horizontal, j4 the gripper rotation relative to the arm (r - j1).
    """

    j1: float
    j2: float
    j3: float
    j4: float


def inverse_kinematics(x, y, z, r):
    """
    Return the joint angles for a cartesian pose, or None if unreachable.

    Same math as the driver's ``calc_inv_kin``.
    """
    if not all(math.isfinite(value) for value in (x, y, z, r)):
        raise ValueError('Pose values must be finite numbers.')
    squared = x * x + y * y + z * z
    try:
        distance = math.sqrt(squared)
        beta = math.atan2(z, math.hypot(x, y))
        psi = math.acos(
            (squared + REAR_ARM_MM ** 2 - FOREARM_MM ** 2)
            / (2.0 * REAR_ARM_MM * distance)
        )
        elbow = math.acos(
            (squared - REAR_ARM_MM ** 2 - FOREARM_MM ** 2)
            / (2.0 * REAR_ARM_MM * FOREARM_MM)
        )
    except (ValueError, ZeroDivisionError):
        return None

    j1 = math.degrees(math.atan2(y, x))
    j2 = 90.0 - math.degrees(beta + psi)
    j3 = math.degrees(elbow) - 90.0 + j2
    return JointAngles(j1, j2, j3, r - j1)


def joint_violation(angles, limits=DEFAULT_LIMITS):
    """Return a message for the first joint outside its limits, else None."""
    j3_low = limits.j3[0] + max(0.0, angles.j2 - limits.j3_coupling_from_j2)
    checks = (
        ('J1', angles.j1, limits.j1[0], limits.j1[1], ''),
        ('J2', angles.j2, limits.j2[0], limits.j2[1], ''),
        ('J3', angles.j3, j3_low, limits.j3[1],
         ' (minimum raised by J2)' if j3_low > limits.j3[0] else ''),
        ('J4', angles.j4, limits.j4[0], limits.j4[1],
         f' (r {angles.j4 + angles.j1:.1f} - J1 {angles.j1:.1f})'),
    )
    for name, value, low, high, note in checks:
        if not low < value < high:
            return (
                f'{name} = {value:.1f} deg{note} outside '
                f'({low:.1f}, {high:.1f}).'
            )
    return None


def check_pose(pose, limits=DEFAULT_LIMITS):
    """Return whether one RobotPose is reachable, as an OperationResult."""
    try:
        angles = inverse_kinematics(pose.x, pose.y, pose.z, pose.r)
        violation = None if angles is None else joint_violation(angles, limits)
    except (AttributeError, TypeError, ValueError) as error:
        return OperationResult(False, str(error), ERROR_WORKFLOW_ERROR)

    if angles is None:
        return OperationResult(
            False,
            f'Position ({pose.x:.1f}, {pose.y:.1f}, {pose.z:.1f}) mm '
            'is out of reach of the arm.',
            ERROR_OUT_OF_WORKSPACE,
        )
    if violation is not None:
        return OperationResult(False, violation, ERROR_OUT_OF_WORKSPACE)
    return OperationResult(True, 'Pose is reachable.')


def check_route(poses, limits=DEFAULT_LIMITS):
    """
    Check every pose in order and report the first one that fails.

    Pass the whole motion, from pick over all waypoints to place, before
    the first move.
    """
    poses = tuple(poses)
    if not poses:
        return OperationResult(False, 'Route is empty.', ERROR_WORKFLOW_ERROR)
    for index, pose in enumerate(poses, start=1):
        result = check_pose(pose, limits)
        if not result.success:
            return OperationResult(
                False,
                f'Pose {index} of {len(poses)}: {result.message}',
                result.error_code,
            )
    return OperationResult(True, f'All {len(poses)} poses are reachable.')


def check_line(start, end, limits=DEFAULT_LIMITS, step_mm=1.0):
    """Check the straight MOVL line from start to end in small steps."""
    distance = math.dist((start.x, start.y, start.z), (end.x, end.y, end.z))
    steps = max(1, math.ceil(distance / step_mm))
    for i in range(1, steps + 1):
        t = i / steps
        pose = RobotPose(*(a + (b - a) * t for a, b in zip(
            (start.x, start.y, start.z, start.r), (end.x, end.y, end.z, end.r))))
        result = check_pose(pose, limits)
        if not result.success:
            return result
    return OperationResult(True, 'Line is reachable.')


def check_pick_and_place(pick, place, waypoints, approach_height, limits=DEFAULT_LIMITS):
    """
    Check one pick-and-place cycle in the order the workflow moves.

    Every target must be reachable, and so must every MOVL line: down and
    up at pick and place, and from above the pick through all waypoints.
    """
    above_pick = RobotPose(pick.x, pick.y, pick.z + approach_height, pick.r)
    above_place = RobotPose(place.x, place.y, place.z + approach_height, place.r)
    waypoints = tuple(waypoints)
    result = check_route((above_pick, pick, *waypoints, above_place, place), limits)
    if not result.success:
        return result
    lines = (
        (above_pick, pick),
        *zip((above_pick,) + waypoints, waypoints),
        (above_place, place),
    )
    for start, end in lines:
        result = check_line(start, end, limits)
        if not result.success:
            return OperationResult(
                False,
                f'MOVL to ({end.x:.1f}, {end.y:.1f}, {end.z:.1f}): {result.message}',
                result.error_code,
            )
    return OperationResult(True, 'Pick-and-place motion is reachable.')
