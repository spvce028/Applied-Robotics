"""Test the unit boundaries and angle conventions shared by M4 components."""

import math

import pytest

from depalletizing_interfaces.units import (
    deg_to_rad, m_to_mm, mm_to_m, normalize_deg, normalize_part_yaw, rad_to_deg,
)


@pytest.mark.parametrize('millimetres, metres', [
    (0.0, 0.0), (1.0, 0.001), (1000.0, 1.0),
    (-250.0, -0.25), (0.001, 0.000001), (1234567.89, 1234.56789),
])
def test_distance_conversions(millimetres, metres):
    """Convert positive, negative and fractional distances in both directions."""
    assert mm_to_m(millimetres) == pytest.approx(metres)
    assert m_to_mm(metres) == pytest.approx(millimetres)


@pytest.mark.parametrize('degrees, radians', [
    (0.0, 0.0), (90.0, math.pi / 2), (-90.0, -math.pi / 2),
    (180.0, math.pi), (-180.0, -math.pi), (360.0, 2 * math.pi),
])
def test_angle_conversions(degrees, radians):
    """Convert degrees and radians without implicitly wrapping tool angles."""
    assert deg_to_rad(degrees) == pytest.approx(radians)
    assert rad_to_deg(radians) == pytest.approx(degrees)


@pytest.mark.parametrize('value', [-1000000.0, -360.0, -0.125, 0.0, 1e-9, 47.8, 720.0])
def test_conversion_round_trips(value):
    """Preserve values when crossing an interface boundary and returning."""
    assert m_to_mm(mm_to_m(value)) == pytest.approx(value)
    assert mm_to_m(m_to_mm(value)) == pytest.approx(value)
    assert rad_to_deg(deg_to_rad(value)) == pytest.approx(value)
    assert deg_to_rad(rad_to_deg(value)) == pytest.approx(value)


@pytest.mark.parametrize('angle, expected', [
    (-720.0, 0.0), (-540.0, 180.0), (-360.0, 0.0),
    (-180.0, 180.0), (-90.0, -90.0), (0.0, 0.0),
    (90.0, 90.0), (180.0, 180.0), (360.0, 0.0), (540.0, 180.0),
    (-180.0 - 1e-8, 180.0 - 1e-8), (-180.0 + 1e-8, -180.0 + 1e-8),
    (180.0 - 1e-8, 180.0 - 1e-8), (180.0 + 1e-8, -180.0 + 1e-8),
])
def test_normalized_degrees(angle, expected):
    """Keep the half-open (-180, 180] boundary and equivalent full rotations."""
    result = normalize_deg(angle)
    assert result == pytest.approx(expected, rel=0, abs=1e-10)
    assert -180.0 < result <= 180.0
    assert normalize_deg(result) == result


@pytest.mark.parametrize('angle, expected', [
    (-360.0, 0.0), (-270.0, 90.0), (-180.0, 0.0),
    (-90.0, 90.0), (0.0, 0.0), (90.0, 90.0),
    (180.0, 0.0), (270.0, 90.0), (360.0, 0.0),
    (-90.0 - 1e-8, 90.0 - 1e-8), (-90.0 + 1e-8, -90.0 + 1e-8),
    (90.0 - 1e-8, 90.0 - 1e-8), (90.0 + 1e-8, -90.0 + 1e-8),
])
def test_normalized_part_yaw(angle, expected):
    """Treat headings 180 degrees apart as equivalent for a rectangular part."""
    result = normalize_part_yaw(angle)
    assert result == pytest.approx(expected, rel=0, abs=1e-10)
    assert -90.0 < result <= 90.0
    assert normalize_part_yaw(result) == result


def test_part_heading_and_absolute_tool_angle_are_distinct():
    """Wrap an object heading explicitly while preserving a converted tool angle."""
    assert normalize_part_yaw(170.0) == -10.0
    assert normalize_deg(170.0) == 170.0
    assert rad_to_deg(deg_to_rad(270.0)) == pytest.approx(270.0)
