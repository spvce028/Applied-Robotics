"""
Single place for unit and angle conversions (M4 decision D2).

Our code, messages and configs use millimetres and degrees in base_link.
Metres and radians are used only at ROS standard interfaces
(TF, markers, joint states). Convert there with these helpers only.
"""
import math


def mm_to_m(value):
    return value / 1000.0


def m_to_mm(value):
    return value * 1000.0


def deg_to_rad(value):
    return math.radians(value)


def rad_to_deg(value):
    return math.degrees(value)


def normalize_deg(angle):
    """Normalise an angle in degrees to the range (-180, 180]."""
    angle = math.fmod(angle, 360.0)
    if angle <= -180.0:
        angle += 360.0
    elif angle > 180.0:
        angle -= 360.0
    return angle


def normalize_part_yaw(angle):
    """Normalise a part yaw in degrees to the range (-90, 90]."""
    angle = normalize_deg(angle)
    if angle <= -90.0:
        angle += 180.0
    elif angle > 90.0:
        angle -= 180.0
    return angle
