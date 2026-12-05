"""Tests for picking detected parts and stopping when none remain."""

from depalletizing_interfaces.detection_cycle import (
    DetectionCycle,
    part_to_pick_pose,
)
from depalletizing_interfaces.errors import (
    ERROR_CANCELLED,
    ERROR_DOES_NOT_FIT,
    ERROR_TIMEOUT,
)
from depalletizing_interfaces.models import OperationResult, RobotPose
from rclpy.task import Future


class Part:
    """Stand-in for depalletizing_msgs/DetectedPart."""

    def __init__(self, part_id, x, y, z, yaw):
        self.id = part_id
        self.x = x
        self.y = y
        self.z = z
        self.yaw = yaw


def place_pose():
    """Return the single configured drop pose."""
    return RobotPose(250.0, 40.0, 60.0, 45.0)


def test_pick_pose_uses_the_detected_top_face_and_yaw():
    """The camera position and yaw become the pick pose."""
    pose = part_to_pick_pose(Part('3', 191.5, -41.6, 30.9, 20.0))

    assert pose == RobotPose(191.5, -41.6, 30.9, 20.0)


def test_parts_are_picked_from_successive_detections():
    """Re-read the camera after each place and stop when the view is empty."""
    views = [
        [Part('3', 10, 0, 20, 15), Part('4', 30, 5, 20, -10)],
        [Part('4', 30, 5, 20, -10)],
        [],
    ]
    calls = []

    def execute_one(source, target, waypoints):
        calls.append((source, target, waypoints))
        return OperationResult(True, 'placed')

    cycle = DetectionCycle(execute_one, lambda: views.pop(0), place_pose())
    result = cycle.run().result()

    assert result.success is True
    assert result.message == 'Placed 2 part(s). No parts left.'
    assert calls == [
        (RobotPose(10, 0, 20, 15), place_pose(), ()),
        (RobotPose(30, 5, 20, -10), place_pose(), ()),
    ]


def test_a_part_still_reported_after_placement_is_not_picked_again():
    """Skip an id that this run already placed."""
    views = [
        [Part('3', 10, 0, 20, 0)],
        [Part('3', 10, 0, 20, 0)],
        [],
    ]
    calls = []

    def execute_one(source, target, waypoints):
        calls.append(source)
        return OperationResult(True)

    cycle = DetectionCycle(execute_one, lambda: views.pop(0), place_pose())
    result = cycle.run().result()

    assert result.success is True
    assert calls == [RobotPose(10, 0, 20, 0)]


def test_timeout_stops_the_loop_before_the_next_part():
    """A timeout does not start another part."""
    calls = []

    def execute_one(source, target, waypoints):
        calls.append(source)
        return OperationResult(False, 'gripper timed out', ERROR_TIMEOUT)

    cycle = DetectionCycle(
        execute_one,
        lambda: [Part('3', 1, 2, 3, 4), Part('4', 5, 6, 7, 8)],
        place_pose(),
    )
    result = cycle.run().result()

    assert result.success is False
    assert result.error_code == ERROR_TIMEOUT
    assert result.message.startswith('Placed 0 part(s).')
    assert calls == [RobotPose(1, 2, 3, 4)]


def test_cancellation_between_parts_skips_the_rest():
    """Do not pick another part after cancellation."""
    cancelled = False
    calls = []

    def execute_one(source, target, waypoints):
        nonlocal cancelled
        calls.append(source)
        cancelled = True
        return OperationResult(True)

    cycle = DetectionCycle(
        execute_one,
        lambda: [Part('3', 1, 0, 0, 0), Part('4', 2, 0, 0, 0)],
        place_pose(),
        is_cancelled=lambda: cancelled,
    )
    result = cycle.run().result()

    assert result.success is False
    assert result.error_code == ERROR_CANCELLED
    assert calls == [RobotPose(1, 0, 0, 0)]


def test_an_empty_view_finishes_without_motion():
    """No detection means the run is finished."""
    def execute_one(source, target, waypoints):
        raise AssertionError('no part should be picked')

    cycle = DetectionCycle(execute_one, lambda: [], place_pose())
    result = cycle.run().result()

    assert result.success is True
    assert result.message == 'Placed 0 part(s). No parts left.'


def test_a_non_finite_detection_does_not_start_motion():
    """Reject a bad camera pose before calling the workflow."""
    def execute_one(source, target, waypoints):
        raise AssertionError('motion must not start')

    cycle = DetectionCycle(
        execute_one,
        lambda: [Part('3', 1, 2, float('nan'), 0)],
        place_pose(),
    )
    result = cycle.run().result()

    assert result.success is False
    assert result.error_code == 'WORKFLOW_ERROR'


def test_the_next_part_waits_for_the_current_future():
    """Do not read the next detection until the current place finishes."""
    pending = Future()
    reads = []
    calls = []

    def latest():
        reads.append(len(calls))
        if not calls:
            return [Part('3', 1, 0, 0, 0), Part('4', 2, 0, 0, 0)]
        return []

    def execute_one(source, target, waypoints):
        calls.append(source)
        return pending

    cycle = DetectionCycle(execute_one, latest, place_pose())
    workflow = cycle.run()

    assert calls == [RobotPose(1, 0, 0, 0)]
    assert reads == [0]
    assert workflow.done() is False

    pending.set_result(OperationResult(True))

    assert workflow.result().success is True
    assert reads == [0, 1]
    assert calls == [RobotPose(1, 0, 0, 0)]


def test_a_rejected_part_does_not_start_motion():
    """A placement rejection stops the loop before the workflow is called."""
    def execute_one(source, target, waypoints):
        raise AssertionError('motion must not start')

    def plan_part(part, pick_pose):
        return OperationResult(False, 'Part does not fit the slot.', ERROR_DOES_NOT_FIT)

    cycle = DetectionCycle(
        execute_one,
        lambda: [Part('3', 1, 2, 3, 4)],
        place_pose(),
        plan_part=plan_part,
    )
    result = cycle.run().result()

    assert result.success is False
    assert result.error_code == ERROR_DOES_NOT_FIT
    assert result.message.startswith('Placed 0 part(s).')
