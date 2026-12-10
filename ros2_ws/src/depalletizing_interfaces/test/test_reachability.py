"""Tests for the joint-limit and reachability check before any move."""

import math

from depalletizing_interfaces.errors import (
    ERROR_OUT_OF_WORKSPACE,
    ERROR_WORKFLOW_ERROR,
)
from depalletizing_interfaces.models import RobotPose
from depalletizing_interfaces.reachability import (
    check_line,
    check_pick_and_place,
    check_pose,
    check_route,
    FOREARM_MM,
    inverse_kinematics,
    joint_violation,
    JointAngles,
    REAR_ARM_MM,
)
import pytest


def pose_at(j1, r, radius=200.0, z=0.0):
    """Return a pose at the given base angle and distance."""
    return RobotPose(
        radius * math.cos(math.radians(j1)),
        radius * math.sin(math.radians(j1)),
        z,
        r,
    )


def forward(angles):
    """Return radius and height of the tool from J2 and J3."""
    j2 = math.radians(angles.j2)
    j3 = math.radians(angles.j3)
    radius = REAR_ARM_MM * math.sin(j2) + FOREARM_MM * math.cos(j3)
    height = REAR_ARM_MM * math.cos(j2) - FOREARM_MM * math.sin(j3)
    return radius, height


@pytest.mark.parametrize('x, y, z', [
    (200.0, 0.0, 0.0),
    (150.0, 80.0, 40.0),
    (230.0, -60.0, -50.0),
    (120.0, 120.0, 100.0),
])
def test_inverse_kinematics_round_trip(x, y, z):
    """Forward kinematics of the IK result returns the requested position."""
    angles = inverse_kinematics(x, y, z, 0.0)
    radius, height = forward(angles)
    assert radius == pytest.approx(math.hypot(x, y), abs=1e-6)
    assert height == pytest.approx(z, abs=1e-6)
    assert angles.j1 == pytest.approx(math.degrees(math.atan2(y, x)))


def test_too_far_is_out_of_reach():
    """Beyond rear arm plus forearm there is no IK solution."""
    assert inverse_kinematics(300.0, 0.0, 0.0, 0.0) is None
    result = check_pose(RobotPose(300.0, 0.0, 0.0, 0.0))
    assert not result.success
    assert result.error_code == ERROR_OUT_OF_WORKSPACE
    assert 'reach' in result.message


def test_origin_is_out_of_reach():
    """The IK divides by the distance; the origin must not crash."""
    assert inverse_kinematics(0.0, 0.0, 0.0, 0.0) is None


def test_behind_the_robot_exceeds_j1():
    """J1 only covers ±125 degrees."""
    result = check_pose(RobotPose(-200.0, 0.0, 0.0, 180.0))
    assert not result.success
    assert result.message.startswith('J1')


@pytest.mark.parametrize('r, reachable', [
    (140.0, True), (-140.0, True),
    (170.0, False), (-170.0, False),
    (200.0, False), (-200.0, False),
])
def test_j4_limit_at_j1_zero(r, reachable):
    """Gripper angles around the J4 limit of ±150 degrees."""
    result = check_pose(pose_at(0.0, r))
    assert result.success is reachable
    if not reachable:
        assert result.message.startswith('J4')


def test_j4_depends_on_j1():
    """The same gripper direction can be valid or not, depending on J1."""
    assert check_pose(pose_at(30.0, 170.0)).success          # J4 = 140
    assert not check_pose(pose_at(-30.0, 170.0)).success     # J4 = 200
    assert not check_pose(pose_at(30.0, -140.0)).success     # J4 = -170
    # Not normalised, as in the driver: 270 is rejected although -90 would fit.
    assert not check_pose(pose_at(-100.0, 170.0)).success    # J4 = 270


def test_limits_are_open_intervals():
    """A value exactly on a limit is rejected, as in the driver."""
    assert joint_violation(JointAngles(125.0, 30.0, 0.0, 0.0)) is not None
    assert joint_violation(JointAngles(124.9, 30.0, 0.0, 0.0)) is None
    assert joint_violation(JointAngles(0.0, 30.0, 0.0, 150.0)) is not None


def test_j2_range_and_j3_maximum():
    """J2 stays inside (-5, 90) and J3 below its maximum of 70 degrees."""
    assert joint_violation(JointAngles(0.0, -5.0, 0.0, 0.0)).startswith('J2')
    assert joint_violation(JointAngles(0.0, 90.0, 60.0, 0.0)).startswith('J2')
    assert joint_violation(JointAngles(0.0, 30.0, 70.0, 0.0)).startswith('J3')
    assert joint_violation(JointAngles(0.0, 30.0, 69.9, 0.0)) is None


def test_j3_minimum_rises_with_j2():
    """Above J2 = 40 the J3 minimum rises by (J2 - 40)."""
    assert joint_violation(JointAngles(0.0, 40.0, 0.0, 0.0)) is None
    message = joint_violation(JointAngles(0.0, 60.0, 0.0, 0.0))
    assert message.startswith('J3')
    assert 'raised by J2' in message
    assert joint_violation(JointAngles(0.0, 60.0, 5.1, 0.0)) is None


@pytest.mark.parametrize('value', [math.nan, math.inf, None])
def test_invalid_pose_values_are_workflow_errors(value):
    """Bad input is a program error, not an unreachable target."""
    result = check_pose(RobotPose(value, 0.0, 0.0, 0.0))
    assert not result.success
    assert result.error_code == ERROR_WORKFLOW_ERROR


def test_route_reports_the_first_failing_pose():
    """Every waypoint is checked; the message names the first failure."""
    route = [
        pose_at(0.0, 0.0),
        pose_at(30.0, 0.0, z=50.0),
        pose_at(-30.0, 170.0, z=50.0),
        RobotPose(300.0, 0.0, 0.0, 0.0),
    ]
    result = check_route(route)
    assert not result.success
    assert result.message.startswith('Pose 3 of 4: J4')
    assert result.error_code == ERROR_OUT_OF_WORKSPACE


def test_route_of_reachable_poses_passes():
    """A route inside every limit is accepted."""
    assert check_route([pose_at(0.0, 0.0), pose_at(20.0, 60.0, z=40.0)]).success


def test_empty_route_fails():
    """An empty route means planning went wrong, not that all is reachable."""
    result = check_route([])
    assert not result.success
    assert result.error_code == ERROR_WORKFLOW_ERROR


def test_movl_line_is_checked_between_reachable_ends():
    """Both ends are reachable, but the straight line crosses the J1 limit."""
    start = RobotPose(-100.0, 173.0, 0.0, 0.0)
    end = RobotPose(-100.0, -173.0, 0.0, 0.0)

    assert check_route([start, end]).success
    result = check_line(start, end)
    assert not result.success
    assert result.message.startswith('J1')


def test_movl_line_inside_the_workspace_passes():
    """A short vertical lift above the pallet is reachable all the way."""
    assert check_line(pose_at(0.0, 0.0), pose_at(0.0, 0.0, z=50.0)).success


def test_pick_and_place_cycle_inside_the_workspace_passes():
    """The simulation cycle from simulation.yaml is reachable end to end."""
    result = check_pick_and_place(
        RobotPose(200.0, 0.0, 50.0, 15.0),
        RobotPose(180.0, 100.0, 50.0, -60.0),
        [
            RobotPose(200.0, 0.0, 150.0, 15.0),
            RobotPose(200.0, 0.0, 150.0, -60.0),
            RobotPose(180.0, 100.0, 150.0, -60.0),
        ],
        approach_height=50.0,
    )
    assert result.success


def test_pick_and_place_rejects_an_unreachable_place_approach():
    """The approach above the place pose is checked, not only the pose."""
    result = check_pick_and_place(
        RobotPose(200.0, 0.0, 50.0, 15.0),
        RobotPose(250.0, 100.0, 50.0, -60.0),
        [],
        approach_height=50.0,
    )
    assert not result.success
    assert result.message.startswith('Pose 3 of 4')


def test_pick_and_place_rejects_a_movl_line_through_the_waypoints():
    """Reachable waypoints joined by a MOVL line across the J1 limit."""
    result = check_pick_and_place(
        RobotPose(-100.0, 173.0, 0.0, 0.0),
        RobotPose(-100.0, -173.0, 0.0, 0.0),
        [RobotPose(-100.0, 173.0, 30.0, 0.0), RobotPose(-100.0, -173.0, 30.0, 0.0)],
        approach_height=30.0,
    )
    assert not result.success
    assert result.message.startswith('MOVL to (-100.0, -173.0, 30.0): J1')


def test_matches_driver_inverse_kinematics():
    """Compare with the original where the DOBOT driver is installed."""
    driver = pytest.importorskip('dobot_kinematics.dobot_inv_kin')
    for x in range(-250, 300, 25):
        for y in range(-250, 300, 25):
            for z in (-80.0, 0.0, 60.0, 120.0):
                ours = inverse_kinematics(float(x), float(y), z, 30.0)
                theirs = driver.calc_inv_kin(float(x), float(y), z, 30.0)
                if theirs is False:
                    assert ours is None, (x, y, z)
                    continue
                assert ours is not None, (x, y, z)
                assert ours.j1 == pytest.approx(theirs[0], abs=1e-6)
                assert ours.j2 == pytest.approx(theirs[1], abs=1e-6)
                assert ours.j3 == pytest.approx(theirs[2], abs=1e-6)
                assert ours.j4 == pytest.approx(theirs[3] - theirs[0], abs=1e-6)
