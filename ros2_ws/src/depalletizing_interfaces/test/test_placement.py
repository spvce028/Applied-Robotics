"""Tests for slot alignment, fit rejection, and the raised placement route."""

from depalletizing_interfaces.errors import (
    ERROR_DOES_NOT_FIT,
    ERROR_OUT_OF_WORKSPACE,
    ERROR_TOO_WIDE_FOR_GRIPPER,
)
from depalletizing_interfaces.models import RobotPose
from depalletizing_interfaces.placement import (
    build_transport_route,
    choose_place_angle,
    plan_placement,
)


class Part:
    def __init__(self, yaw, length, width):
        self.yaw = yaw
        self.length = length
        self.width = width


def test_closer_slot_alignment_is_chosen():
    """A part matches the slot in two directions. Use the smaller turn."""
    assert choose_place_angle(20.0, 0.0) == 0.0
    assert choose_place_angle(10.0, 80.0) == 80.0
    assert choose_place_angle(170.0, 10.0) == -170.0


def test_j4_limit_rejects_before_a_route_exists():
    """Do not build waypoints when even the smaller turn exceeds J4."""
    result, place, route = plan_placement(
        Part(yaw=0.0, length=40.0, width=15.0),
        RobotPose(10, 0, 20, 0),
        RobotPose(80, 40, 30, 0),
        slot_yaw=80.0,
        slot_length=74.0,
        slot_width=33.0,
        approach_height=50.0,
        j4_limit=10.0,
    )

    assert result.success is False
    assert result.error_code == ERROR_OUT_OF_WORKSPACE
    assert place is None
    assert route == ()


def test_oversized_part_is_rejected_without_waypoints():
    """A part longer than the slot produces no movement goals."""
    result, place, route = plan_placement(
        Part(yaw=15.0, length=80.0, width=15.0),
        RobotPose(10, 0, 20, 15),
        RobotPose(80, 40, 30, 0),
        slot_yaw=0.0,
        slot_length=74.0,
        slot_width=33.0,
        approach_height=50.0,
    )

    assert result.success is False
    assert result.error_code == ERROR_DOES_NOT_FIT
    assert place is None
    assert route == ()


def test_too_wide_part_is_rejected_without_waypoints():
    """Reject parts wider than the measured gripper opening before motion."""
    result, place, route = plan_placement(
        Part(yaw=0.0, length=47.8, width=30.0),
        RobotPose(10, 0, 20, 0),
        RobotPose(80, 40, 30, 0),
        slot_yaw=0.0,
        slot_length=74.0,
        slot_width=33.0,
        approach_height=50.0,
        gripper_max_opening=27.5,
    )

    assert result.success is False
    assert result.error_code == ERROR_TOO_WIDE_FOR_GRIPPER
    assert place is None
    assert route == ()


def test_gripper_width_boundary_is_accepted():
    """A part whose width equals the measured opening is allowed."""
    result, place, route = plan_placement(
        Part(yaw=0.0, length=47.8, width=27.5),
        RobotPose(10, 0, 20, 0),
        RobotPose(80, 40, 30, 0),
        slot_yaw=0.0,
        slot_length=74.0,
        slot_width=33.0,
        approach_height=50.0,
        gripper_max_opening=27.5,
    )

    assert result.success is True
    assert place is not None
    assert len(route) == 4


def test_route_lifts_rotates_with_a_nudge_and_lowers():
    """Rotate only after reaching a safe height, and not at fixed XYZ."""
    pick = RobotPose(200.0, 0.0, 50.0, 15.0)
    drop = RobotPose(250.0, 100.0, 50.0, 0.0)
    result, place, route = plan_placement(
        Part(yaw=15.0, length=47.8, width=15.8),
        pick,
        drop,
        slot_yaw=0.0,
        slot_length=74.0,
        slot_width=33.0,
        approach_height=50.0,
    )

    assert result.success is True
    assert place.r == 0.0
    lifted, arrived, rotated, lowered = route
    assert lifted == RobotPose(200.0, 0.0, 150.0, 15.0)
    assert arrived == RobotPose(250.0, 100.0, 150.0, 15.0)
    assert rotated.r == 0.0
    assert rotated.z == 150.0
    assert (rotated.x, rotated.y) != (arrived.x, arrived.y)
    assert lowered == RobotPose(250.0, 100.0, 100.0, 0.0)
    assert lifted.z > pick.z + 50.0
    assert lifted.z > drop.z + 50.0


def test_build_route_keeps_pick_angle_until_the_rotation_step():
    """The horizontal travel happens before the angle changes."""
    route = build_transport_route(
        RobotPose(1, 2, 3, 20),
        RobotPose(4, 5, 6, -30),
        approach_height=10.0,
        clearance=20.0,
    )

    assert [pose.r for pose in route] == [20.0, 20.0, -30.0, -30.0]
    assert route[0].z == route[1].z == route[2].z == 36.0
