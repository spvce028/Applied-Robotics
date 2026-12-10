"""
Choose a slot-aligned place angle and the raised route that reaches it.

The robot driver still receives an absolute ``r`` and does not choose a
shortest path. This module makes that choice before any goal is sent. A long
part matches the slot in two directions, 180 degrees apart. The direction
closer to the current gripper angle is used, because that is the smaller J4
move while J1 stays put. J4 cannot travel more than ±150 degrees.

A pure rotation at fixed XYZ hangs the upstream validator unless its patch is
applied, so the rotation step also moves one millimetre.
"""

import math

from .errors import (
    ERROR_DOES_NOT_FIT,
    ERROR_OUT_OF_WORKSPACE,
    ERROR_TOO_WIDE_FOR_GRIPPER,
    ERROR_WORKFLOW_ERROR,
)
from .models import OperationResult, RobotPose
from .reachability import check_line, check_pose, DEFAULT_LIMITS
from .units import normalize_deg


J4_LIMIT_DEG = 150.0
ROTATION_NUDGE_MM = 1.0


def _finite(value):
    return (
        isinstance(value, (int, float))
        and not isinstance(value, bool)
        and math.isfinite(value)
    )


def _delta(origin, target):
    return normalize_deg(target - origin)


def choose_place_angle(part_yaw, slot_yaw, j4_limit=J4_LIMIT_DEG):
    """
    Return the slot alignment that needs the smaller J4 rotation.

    Raises ValueError when that rotation still exceeds ``j4_limit``.
    """
    if not _finite(part_yaw) or not _finite(slot_yaw) or not _finite(j4_limit):
        raise ValueError('Placement angles must be finite numbers.')
    if j4_limit <= 0.0:
        raise ValueError('J4 limit must be greater than zero.')

    current = normalize_deg(part_yaw)
    candidates = (
        normalize_deg(slot_yaw),
        normalize_deg(slot_yaw + 180.0),
    )
    chosen = min(
        candidates,
        key=lambda target: (abs(_delta(current, target)), abs(target), target),
    )
    change = _delta(current, chosen)
    if abs(change) > j4_limit:
        raise ValueError(
            f'J4 rotation of {change:.1f} deg exceeds ±{j4_limit:.1f} deg.'
        )
    return chosen


def part_fits_slot(length, width, slot_length, slot_width):
    """Check whether both footprint sides fit within the configured slot."""
    if not all(_finite(value) for value in (length, width, slot_length, slot_width)):
        raise ValueError('Part and slot sizes must be finite numbers.')
    if min(length, width, slot_length, slot_width) <= 0.0:
        raise ValueError('Part and slot sizes must be greater than zero.')
    return length <= slot_length and width <= slot_width


def part_fits_gripper(width, max_opening):
    """Check whether the part's short side can enter the measured gripper."""
    if not all(_finite(value) for value in (width, max_opening)):
        raise ValueError('Part width and gripper opening must be finite numbers.')
    if min(width, max_opening) <= 0.0:
        raise ValueError('Part width and gripper opening must be greater than zero.')
    return width <= max_opening


def _highest_reachable_z(poses, low, high, limits):
    for step in range(int(high - low) + 1):
        z = high - step
        if all(
            check_pose(RobotPose(pose.x, pose.y, z, pose.r), limits).success
            for pose in poses
        ):
            return z
    return None


def build_transport_route(
    pick,
    place,
    approach_height,
    clearance=50.0,
    nudge_mm=ROTATION_NUDGE_MM,
    limits=DEFAULT_LIMITS,
):
    """
    Lift, travel, then rotate with a small move above the place pose.

    The travel height is approach plus clearance above the higher of both
    poses, lowered to what the arm can reach above the place pose. If the
    pick side cannot reach that height, the lift stops lower and the travel
    rises towards the place pose. Raises ValueError when no reachable height
    stays above both approach poses, or when a MOVL line leaves the workspace.
    """
    if not _finite(approach_height) or approach_height <= 0.0:
        raise ValueError('Approach height must be finite and greater than zero.')
    if not _finite(clearance) or clearance <= 0.0:
        raise ValueError('Transport clearance must be finite and greater than zero.')
    if not _finite(nudge_mm) or nudge_mm == 0.0:
        raise ValueError('Rotation nudge must be a non-zero finite distance.')

    above_pick = RobotPose(
        pick.x, pick.y, pick.z + approach_height, pick.r, pick.frame_id,
    )
    desired_z = max(pick.z, place.z) + approach_height + clearance
    place_z = _highest_reachable_z(
        (
            RobotPose(place.x, place.y, 0.0, pick.r),
            RobotPose(place.x + nudge_mm, place.y, 0.0, place.r),
        ),
        place.z + approach_height,
        desired_z,
        limits,
    )
    if place_z is None:
        raise ValueError('No reachable transport height above the place pose.')
    pick_z = _highest_reachable_z((pick,), above_pick.z, place_z, limits)
    if pick_z is None:
        raise ValueError('No reachable transport height above the pick pose.')

    lifted = RobotPose(pick.x, pick.y, pick_z, pick.r, pick.frame_id)
    arrived = RobotPose(place.x, place.y, place_z, pick.r, place.frame_id)
    rotated = RobotPose(
        place.x + nudge_mm, place.y, place_z, place.r, place.frame_id,
    )
    route = (lifted, arrived, rotated)
    for start, end in zip((above_pick,) + route, route):
        result = check_line(start, end, limits)
        if not result.success:
            raise ValueError(f'Transport route leaves the workspace: {result.message}')
    return route


def plan_placement(
    part,
    pick_pose,
    place_position,
    slot_yaw,
    slot_length,
    slot_width,
    approach_height,
    clearance=50.0,
    j4_limit=J4_LIMIT_DEG,
    gripper_max_opening=None,
):
    """
    Return a failure, or the place pose and its transport route.

    A part that does not fit produces no waypoints, so nothing is sent to the
    robot. The configured slot size is expected to already include clearance.
    """
    try:
        fits = part_fits_slot(
            part.length, part.width, slot_length, slot_width,
        )
    except (AttributeError, ValueError) as error:
        return (
            OperationResult(False, str(error), ERROR_WORKFLOW_ERROR),
            None,
            (),
        )

    if not fits:
        return (
            OperationResult(
                False,
                'Part does not fit the slot.',
                ERROR_DOES_NOT_FIT,
            ),
            None,
            (),
        )

    if gripper_max_opening is not None:
        try:
            graspable = part_fits_gripper(part.width, gripper_max_opening)
        except (AttributeError, ValueError) as error:
            return (
                OperationResult(False, str(error), ERROR_WORKFLOW_ERROR),
                None,
                (),
            )
        if not graspable:
            return (
                OperationResult(
                    False,
                    'Part is too wide for the gripper opening.',
                    ERROR_TOO_WIDE_FOR_GRIPPER,
                ),
                None,
                (),
            )

    try:
        place_r = choose_place_angle(part.yaw, slot_yaw, j4_limit)
    except (AttributeError, ValueError) as error:
        return (
            OperationResult(False, str(error), ERROR_OUT_OF_WORKSPACE),
            None,
            (),
        )

    place_pose = RobotPose(
        place_position.x,
        place_position.y,
        place_position.z,
        place_r,
        place_position.frame_id,
    )
    try:
        route = build_transport_route(
            pick_pose, place_pose, approach_height, clearance,
        )
    except ValueError as error:
        return (
            OperationResult(False, str(error), ERROR_OUT_OF_WORKSPACE),
            None,
            (),
        )
    return OperationResult(True, 'Placement route ready.'), place_pose, route
