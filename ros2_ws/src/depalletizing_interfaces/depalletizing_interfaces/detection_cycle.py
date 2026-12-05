"""Pick detected parts one at a time and place each at the same drop pose."""

from collections.abc import Callable, Iterable

from rclpy.task import Future

from .errors import ERROR_CANCELLED, ERROR_TIMEOUT, ERROR_WORKFLOW_ERROR
from .models import OperationResult, RobotPose


def part_to_pick_pose(part) -> RobotPose:
    """
    Build a pick pose from one detected part.

    ``z`` is the top face reported by the camera. ``yaw`` is the gripper
    angle for the pick. The place angle is not derived here.
    """
    values = {
        'x': part.x,
        'y': part.y,
        'z': part.z,
        'yaw': part.yaw,
    }
    invalid = [
        name for name, value in values.items()
        if isinstance(value, bool) or not isinstance(value, (int, float))
        or value != value or value in (float('inf'), float('-inf'))
    ]
    if invalid:
        raise ValueError(
            f'Part {part.id!r} has a non-finite pose field: '
            + ', '.join(invalid)
        )
    if not str(part.id):
        raise ValueError('A detected part must have an id.')
    return RobotPose(
        x=float(part.x),
        y=float(part.y),
        z=float(part.z),
        r=float(part.yaw),
    )


class DetectionCycle:
    """
    Place every part from the latest detection, then stop when none remain.

    ``latest_parts`` is called again after each successful place, so a part
    that leaves the camera view is not picked twice. Parts already placed in
    this run are skipped if a later message still contains them. Any failed
    place, including a timeout, stops the loop.
    """

    def __init__(
        self,
        execute_one: Callable[[RobotPose, RobotPose, tuple], Future],
        latest_parts: Callable[[], Iterable],
        place_pose: RobotPose,
        is_cancelled: Callable[[], bool] = lambda: False,
        transport_waypoints: Iterable[RobotPose] = (),
        plan_part: Callable | None = None,
    ):
        """
        Store the single-part workflow and the detection source.

        ``plan_part(part, pick_pose)`` may return an OperationResult to reject
        the part before motion, or ``(place_pose, waypoints)`` for that part.
        """
        self._execute_one = execute_one
        self._latest_parts = latest_parts
        self._place_pose = place_pose
        self._is_cancelled = is_cancelled
        self._transport_waypoints = tuple(transport_waypoints)
        self._plan_part = plan_part

    def run(self) -> Future:
        """Return a Future resolved when the loop finishes or stops."""
        cycle_future = Future()
        completed_ids = set()
        placed = 0

        def finish(result):
            if not cycle_future.done():
                cycle_future.set_result(result)

        def fail(message):
            finish(OperationResult(
                False,
                f'Placed {placed} part(s). {message}',
                ERROR_WORKFLOW_ERROR,
            ))

        def pick_next():
            nonlocal placed
            if cycle_future.done():
                return
            try:
                if self._is_cancelled():
                    finish(OperationResult(
                        False,
                        f'Placed {placed} part(s). '
                        'Cancelled before the next part.',
                        ERROR_CANCELLED,
                    ))
                    return
            except Exception as error:
                fail(f'Cancellation check failed: {error}')
                return

            try:
                parts = tuple(self._latest_parts())
            except Exception as error:
                fail(f'Could not read detections: {error}')
                return

            remaining = [
                part for part in parts
                if str(getattr(part, 'id', '')) not in completed_ids
            ]
            if not remaining:
                finish(OperationResult(
                    True,
                    f'Placed {placed} part(s). No parts left.',
                ))
                return

            part = remaining[0]
            try:
                pick_pose = part_to_pick_pose(part)
            except (ValueError, AttributeError) as error:
                fail(str(error))
                return

            place_pose = self._place_pose
            waypoints = self._transport_waypoints
            if self._plan_part is not None:
                try:
                    planned = self._plan_part(part, pick_pose)
                except Exception as error:
                    fail(f'Could not plan placement: {error}')
                    return
                if isinstance(planned, OperationResult):
                    finish(OperationResult(
                        False,
                        f'Placed {placed} part(s). {planned.message}',
                        planned.error_code,
                    ))
                    return
                place_pose, waypoints = planned

            try:
                result = self._execute_one(
                    pick_pose,
                    place_pose,
                    tuple(waypoints),
                )
                if isinstance(result, OperationResult):
                    operation_future = Future()
                    operation_future.set_result(result)
                elif isinstance(result, Future):
                    operation_future = result
                else:
                    raise TypeError(
                        'A part cycle must return Future or OperationResult.'
                    )
            except Exception as error:
                fail(f'Could not start a part cycle: {error}')
                return

            def completed(operation_future, part_id=str(part.id)):
                nonlocal placed
                if cycle_future.done():
                    return
                try:
                    outcome = operation_future.result()
                    if not isinstance(outcome, OperationResult):
                        raise TypeError(
                            'A part cycle must contain OperationResult.'
                        )
                    if not outcome.success:
                        message = outcome.message
                        if outcome.error_code == ERROR_TIMEOUT:
                            message = f'Timeout stopped the loop. {message}'
                        finish(OperationResult(
                            False,
                            f'Placed {placed} part(s). {message}',
                            outcome.error_code,
                        ))
                        return
                    completed_ids.add(part_id)
                    placed += 1
                    pick_next()
                except Exception as error:
                    fail(f'Part cycle failed: {error}')

            operation_future.add_done_callback(completed)

        pick_next()
        return cycle_future
