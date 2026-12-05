"""Check the generated detection interface in a built ROS 2 workspace."""

import pytest

pytest.importorskip('depalletizing_msgs.msg._detected_part',
                    reason='Build and source depalletizing_msgs to run ROS message tests')
pytest.importorskip('rclpy.serialization')

from depalletizing_msgs.msg import DetectedPart, DetectedPartArray  # noqa: E402
from rclpy.serialization import deserialize_message, serialize_message  # noqa: E402


def test_detection_snapshot_serialization():
    """Preserve all typed fields, units and header through ROS serialization."""
    snapshot = DetectedPartArray()
    snapshot.header.frame_id = 'base_link'
    snapshot.header.stamp.sec = 10
    snapshot.header.stamp.nanosec = 123
    expected = dict(id='3', x=191.5, y=-41.6, z=30.9, yaw=20.0,
                    length=47.8, width=15.8, height=20.9, confidence=1.0)
    snapshot.parts = [DetectedPart(**expected)]
    received = deserialize_message(serialize_message(snapshot), DetectedPartArray)
    assert received.header == snapshot.header
    assert len(received.parts) == 1
    for name, value in expected.items():
        assert getattr(received.parts[0], name) == value


def test_empty_snapshot_serialization():
    """An observed empty view remains a valid complete snapshot."""
    snapshot = DetectedPartArray()
    snapshot.header.frame_id = 'base_link'
    received = deserialize_message(serialize_message(snapshot), DetectedPartArray)
    assert received.header.frame_id == 'base_link'
    assert received.parts == []
