"""
Turn a simulated pose into joint positions for the RViz model.

Same as what the DOBOT driver's state publisher sends on ``joint_states``
for the real robot, so the model moves the same way in both modes:
joints 1, 2 and 4 are the driver's J1, J2 and J4 (J4 = r - J1).
Joint 3 is J3 - J2, because the URDF measures the elbow relative to the
rear arm while the driver measures the forearm against the horizontal.
Angles are in radians, the gripper's prismatic joint in metres.
"""

import math

from depalletizing_interfaces.reachability import inverse_kinematics, joint_violation


JOINT_NAMES = (
    'magician_joint_1',
    'magician_joint_2',
    'magician_joint_3',
    'magician_joint_4',
    'magician_joint_prismatic_l',
)
GRIPPER_OPEN_M = 0.0135
GRIPPER_CLOSED_M = 0.0


def gripper_width_for(status, current_width):
    """Map a Gripper status to the prismatic joint width."""
    if status == 'opened':
        return GRIPPER_OPEN_M
    if status == 'closed':
        return GRIPPER_CLOSED_M
    return current_width


def rviz_joint_positions(pose, gripper_width_m=GRIPPER_CLOSED_M):
    """
    Return the five joint positions for an [x, y, z, r] pose.

    Returns None when the pose is invalid, out of reach or outside the joint limits.
    """
    try:
        x, y, z, r = (float(value) for value in pose)
        angles = inverse_kinematics(x, y, z, r)
    except (TypeError, ValueError):
        return None
    if angles is None or joint_violation(angles) is not None:
        return None
    return [
        math.radians(angles.j1),
        math.radians(angles.j2),
        math.radians(angles.j3 - angles.j2),
        math.radians(angles.j4),
        float(gripper_width_m),
    ]
