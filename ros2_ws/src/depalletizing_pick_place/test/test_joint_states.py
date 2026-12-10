"""Tests for the joint positions the simulation sends to the RViz model."""

import math

from depalletizing_interfaces.reachability import inverse_kinematics
from depalletizing_pick_place.simulation.joint_states import (
    GRIPPER_OPEN_M,
    gripper_width_for,
    rviz_joint_positions,
)
import pytest


def test_positions_use_radians_and_relative_elbow():
    """Joint 3 is J3 - J2 and all angles are in radians."""
    pose = [150.0, 80.0, 40.0, 50.0]
    angles = inverse_kinematics(*pose)

    positions = rviz_joint_positions(pose)

    assert positions == pytest.approx([
        math.radians(angles.j1),
        math.radians(angles.j2),
        math.radians(angles.j3 - angles.j2),
        math.radians(angles.j4),
        0.0,
    ])


@pytest.mark.parametrize('pose', [
    [300.0, 0.0, 0.0, 0.0],
    [191.5, -41.6, 180.0, 20.0],
    [0.0, 0.0, 0.0, 0.0],
    [math.nan, 0.0, 0.0, 0.0],
    [200.0, 0.0, 0.0],
    None,
])
def test_unreachable_or_malformed_pose_has_no_positions(pose):
    """Invalid, unreachable or joint-limit-violating poses return None."""
    assert rviz_joint_positions(pose) is None


def test_gripper_status_mapping():
    """Opened and closed as in the driver; anything else keeps the width."""
    assert gripper_width_for('opened', 0.0) == pytest.approx(GRIPPER_OPEN_M)
    assert gripper_width_for('closed', GRIPPER_OPEN_M) == 0.0
    assert gripper_width_for('moving', 0.005) == 0.005
