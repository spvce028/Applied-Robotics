import rclpy
import threading
import math
import signal
import time
from array import array

from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.exceptions import ParameterUninitializedException
from rclpy.task import Future
from rclpy.signals import SignalHandlerOptions
from std_srvs.srv import Trigger

from depalletizing_interfaces.detection_cycle import DetectionCycle
from depalletizing_interfaces.models import OperationResult, RobotPose
from depalletizing_interfaces.placement import plan_placement
from depalletizing_interfaces.reachability import check_pick_and_place
from depalletizing_interfaces.workflow import PickAndPlaceWorkflow
from depalletizing_interfaces.waypoints import WaypointExecutor
from depalletizing_pick_place.pick_place import MOVL, PickPlace
from depalletizing_pick_place.drivers.robot_driver import DobotActionRobot, WorkspaceLimits
from depalletizing_pick_place.drivers.gripper_client import GripperClient


class DepalletizingMainNode(Node):

    def __init__(self, *, parameter_overrides=None):
        super().__init__(
            'depalletizing_main_node',
            parameter_overrides=parameter_overrides,
        )

        # Required pick and place positions, without default values
        self.declare_parameter('pick_x', rclpy.Parameter.Type.DOUBLE)
        self.declare_parameter('pick_y', rclpy.Parameter.Type.DOUBLE)
        self.declare_parameter('pick_z', rclpy.Parameter.Type.DOUBLE)
        self.declare_parameter('pick_r', rclpy.Parameter.Type.DOUBLE)

        self.declare_parameter('place_x', rclpy.Parameter.Type.DOUBLE)
        self.declare_parameter('place_y', rclpy.Parameter.Type.DOUBLE)
        self.declare_parameter('place_z', rclpy.Parameter.Type.DOUBLE)
        self.declare_parameter('place_r', rclpy.Parameter.Type.DOUBLE)

        # Required motion parameters
        self.declare_parameter('velocity_ratio', rclpy.Parameter.Type.DOUBLE)
        self.declare_parameter('acceleration_ratio', rclpy.Parameter.Type.DOUBLE)
        self.declare_parameter('movement_timeout', rclpy.Parameter.Type.DOUBLE)
        self.declare_parameter('approach_height', rclpy.Parameter.Type.DOUBLE)

        # Slot alignment for detected parts. Defaults match config/scene.yaml
        # until the cardboard slot is measured. slot_yaw is the long side, not
        # the 45 degree incline of the slot face.
        self.declare_parameter('slot_yaw', 0.0)
        self.declare_parameter('slot_length', 74.0)
        self.declare_parameter('slot_width', 33.0)
        self.declare_parameter('transport_clearance', 50.0)
        # Measured safe gripper opening (mm). Parts wider than this are rejected
        # before motion. Placeholder until the real gripper is measured.
        self.declare_parameter('gripper_max_opening', 27.5)

        # Required gripper parameters
        self.declare_parameter('gripper_service_name', rclpy.Parameter.Type.STRING)
        self.declare_parameter('gripper_timeout', rclpy.Parameter.Type.DOUBLE)
        self.declare_parameter('keep_compressor_running', rclpy.Parameter.Type.BOOL)

        # ROS parameters cannot contain nested lists. Each four numbers form
        # one pose: [x, y, z, r, x, y, z, r, ...]. Empty means direct pick/place.
        # Dynamic typing permits an empty YAML list; values are checked below.
        self.declare_parameter(
            'transport_waypoints', [],
            descriptor=ParameterDescriptor(dynamic_typing=True),
        )

        # Optional workspace limits (conservative defaults)
        self.declare_parameter('workspace_x_min', -320.0)
        self.declare_parameter('workspace_x_max', 320.0)
        self.declare_parameter('workspace_y_min', -320.0)
        self.declare_parameter('workspace_y_max', 320.0)
        self.declare_parameter('workspace_z_min', -100.0)
        self.declare_parameter('workspace_z_max', 300.0)
        self.declare_parameter('workspace_r_min', -360.0)
        self.declare_parameter('workspace_r_max', 360.0)

        # Only Position Params
        required_pose_parameters = (
            'pick_x', 'pick_y', 'pick_z', 'pick_r',
            'place_x', 'place_y', 'place_z', 'place_r',
        )

        # ALL Params
        required_parameters = required_pose_parameters + (
            'velocity_ratio',
            'acceleration_ratio',
            'movement_timeout',
            'approach_height',
            'gripper_service_name',
            'gripper_timeout',
            'keep_compressor_running',
        )

        # Checking if Params are missing
        missing_parameters = []

        # Loop checks all Params
        for name in required_parameters:
            try:
                self.get_parameter(name)
            except ParameterUninitializedException:
                missing_parameters.append(name)

        if missing_parameters:
            message = (
                'Missing required parameters: '
                + ', '.join(missing_parameters)
            )
            self.get_logger().fatal(message)
            raise RuntimeError(message)

        # Checking if Params are invalid for Position Params
        invalid_parameters = []

        for name in required_pose_parameters:
            value = self.get_parameter(name).value

            if not math.isfinite(value):
                invalid_parameters.append(name)

        if invalid_parameters:
            message = (
                'Parameters must be finite numbers: '
                + ', '.join(invalid_parameters)
            )
            self.get_logger().fatal(message)
            raise RuntimeError(message)


        parameter_errors = []

        # Checking if Params are invalid for the other Params (if they are in scope, etc.)
        for name in ('velocity_ratio', 'acceleration_ratio'):
            value = self.get_parameter(name).value

            if not math.isfinite(value) or not 0.0 < value <= 1.0:
                parameter_errors.append(f'{name} must be within (0.0, 1.0]')

        for name in ('movement_timeout', 'gripper_timeout', 'approach_height'):
            value = self.get_parameter(name).value

            if not math.isfinite(value) or value <= 0.0:
                parameter_errors.append(f'{name} must be finite and greater than zero')

        service_name = self.get_parameter('gripper_service_name').value

        if not service_name.strip():
            parameter_errors.append('gripper_service_name must not be empty')

        if parameter_errors:
            message = 'Invalid configuration: ' + '; '.join(parameter_errors)
            self.get_logger().fatal(message)
            raise RuntimeError(message)


        try:
            workspace_limits = WorkspaceLimits(
                x=(
                    self.get_parameter('workspace_x_min').value,
                    self.get_parameter('workspace_x_max').value,
                ),
                y=(
                    self.get_parameter('workspace_y_min').value,
                    self.get_parameter('workspace_y_max').value,
                ),
                z=(
                    self.get_parameter('workspace_z_min').value,
                    self.get_parameter('workspace_z_max').value,
                ),
                r=(
                    self.get_parameter('workspace_r_min').value,
                    self.get_parameter('workspace_r_max').value,
                ),
            )
        except ValueError as exc:
            message = f'Invalid workspace limits: {exc}'
            self.get_logger().fatal(message)
            raise RuntimeError(message) from exc

        self._workspace_limits = workspace_limits
        # Reject malformed/out-of-bounds transport before creating any drivers.
        self._read_transport_waypoints()

        # Initialize drivers
        self.robot = DobotActionRobot(
            self,
            velocity_ratio=self.get_parameter('velocity_ratio').value,
            acceleration_ratio=self.get_parameter('acceleration_ratio').value,
            movement_timeout=self.get_parameter('movement_timeout').value,
            workspace_limits=workspace_limits,
        )

        self.gripper = GripperClient(
            self,
            service_name=self.get_parameter('gripper_service_name').value,
            timeout_sec=self.get_parameter('gripper_timeout').value,
            keep_compressor_running=(
                self.get_parameter('keep_compressor_running').value
            ),
        )

        self._cancel_requested = threading.Event()
        # Once shutdown starts, no new command may reserve the execution slot.
        self._shutdown_requested = threading.Event()

        self.pick_place = PickPlace(
            self.robot,
            self.gripper,
            approach_height=self.get_parameter('approach_height').value,
            is_cancelled=self._cancel_requested.is_set,
        )

        self.waypoint_executor = WaypointExecutor(
            lambda pose: self.robot.move_to(pose, motion_type=MOVL),
            is_cancelled=self._cancel_requested.is_set,
        )

        self.workflow = PickAndPlaceWorkflow(
            self.pick_place.pick_object,
            self.pick_place.place_object,
            is_cancelled=self._cancel_requested.is_set,
            move_through_waypoints=self.waypoint_executor.move_through_waypoints,
        )

        self._workflow_running = False

        # Block new starts while cancellation is handed to the robot driver.
        self._cancel_dispatching = False

        self._homing_confirmed = False

        self._workflow_lock = threading.Lock()
        self._detections_lock = threading.Lock()
        # None means no camera message has arrived. An empty tuple is a real
        # reading with nothing left in view.
        self._latest_parts = None
        self._subscribe_to_detections()

        # Create an explicit service trigger instead of automatic startup
        self.start_service = self.create_service(
            Trigger,
            '/start_depalletizing',
            self.handle_start_service
        )

        self.confirm_homing_service = self.create_service(
            Trigger,
            '/confirm_homing',
            self.handle_confirm_homing,
        )

        self.cancel_service = self.create_service(
            Trigger,
            '/cancel_depalletizing',
            self.handle_cancel_service,
        )

        self.reset_fault_service = self.create_service(
            Trigger,
            '/reset_fault',
            self.handle_reset_fault,
        )

        self.manual_pick_service = self.create_service(
            Trigger,
            '/manual/pick',
            self.handle_manual_pick,
        )

        self.manual_place_service = self.create_service(
            Trigger,
            '/manual/place',
            self.handle_manual_place,
        )

        self.manual_open_gripper_service = self.create_service(
            Trigger,
            '/manual/open_gripper',
            self.handle_manual_open_gripper,
        )

        self.manual_close_gripper_service = self.create_service(
            Trigger,
            '/manual/close_gripper',
            self.handle_manual_close_gripper,
        )

        self.get_logger().info(
            "Depalletizing node initialized in IDLE state. "
            "Call service '/start_depalletizing' to begin workflow."
        )

    def handle_confirm_homing(self, request, response):
        """Record manual homing confirmation without moving the robot."""
        with self._workflow_lock:
            if (
                self._shutdown_requested.is_set()
                or self._workflow_running
                or self._cancel_dispatching
                or self.robot.is_busy
            ):
                response.success = False
                response.message = (
                    'Cannot confirm homing while an operation is active.'
                )
                return response

            if self.robot.is_faulted:
                response.success = False
                response.message = (
                    'Cannot confirm homing while the robot driver is faulted.'
                )
                return response

            self._homing_confirmed = True

        response.success = True
        response.message = 'Manual homing confirmed. No movement was commanded.'
        self.get_logger().info(response.message)
        return response

    def handle_cancel_service(self, request, response):
        """Request cancellation without waiting for movement completion."""
        with self._workflow_lock:
            if self._cancel_dispatching:
                response.success = False
                response.message = 'A cancellation request is being dispatched.'
                return response

            # Cancellation must also work when homing or reachability checks fail.
            if not self._workflow_running and not self.robot.is_busy:
                response.success = False
                response.message = 'No active operation to cancel.'
                return response

            # Prevent subsequent pick/place steps, including after a gripper reply.
            self._cancel_requested.set()
            self._cancel_dispatching = True

        try:
            # Driver callbacks can finish the workflow and acquire our lock.
            # Dispatch outside it; _cancel_dispatching blocks a new start meanwhile.
            self.robot.cancel_current_goal()
            response.success = True
            response.message = (
                'Cancellation requested. Robot standstill is not yet confirmed.'
            )
        except Exception as error:
            # Keep the event set even if the driver cannot send the request.
            response.success = False
            response.message = f'Failed to request robot cancellation: {error}'
            self.get_logger().error(response.message)
        finally:
            with self._workflow_lock:
                self._cancel_dispatching = False

        # Completion callbacks, not this acknowledgement, release the workflow.
        return response

    def handle_reset_fault(self, request, response):
        """Reset an idle driver without overriding its movement lock."""
        with self._workflow_lock:
            # Recovery must not overlap a workflow, movement or cancel dispatch.
            if (
                self._shutdown_requested.is_set()
                or self._workflow_running
                or self._cancel_dispatching
                or self.robot.is_busy
            ):
                response.success = False
                response.message = (
                    'Cannot reset fault while an operation may still be active.'
                )
                return response

            if not self.robot.is_faulted:
                response.success = True
                response.message = 'Robot driver is not faulted. No reset needed.'
                return response

            # Recovery does not establish a valid reference position. Require
            # fresh manual homing confirmation before any subsequent movement.
            self._homing_confirmed = False
            try:
                # Never force-release an uncertain movement in a service reset.
                reset = self.robot.reset_fault(force=False)
            except Exception as error:
                response.success = False
                response.message = f'Failed to reset robot fault: {error}'
                self.get_logger().error(response.message)
                return response

            response.success = bool(reset) and not self.robot.is_faulted
            if response.success:
                response.message = (
                    'Robot driver fault reset. Verify the robot reference '
                    'and confirm manual homing before starting again.'
                )
            else:
                response.message = 'Robot driver fault reset was refused.'

        # This service neither starts a workflow nor clears a pending cancel event.
        return response

    def _check_preconditions(self) -> str | None:
        """Return a rejection reason or None; caller must hold the lock."""
        if self._shutdown_requested.is_set():
            return 'Node is shutting down. New operations are disabled.'

        if self._workflow_running or self._cancel_dispatching:
            return 'An operation is already running.'

        if not self._homing_confirmed:
            return (
                'Homing has not been confirmed. '
                'Perform homing manually and confirm it before starting.'
            )

        if self.robot.is_faulted:
            return 'Robot driver is faulted. Recovery is required.'

        if self.robot.is_busy:
            return 'Robot driver is busy.'

        if not self.robot.server_is_ready():
            return 'Dobot Action Server is unavailable.'

        if not self.gripper.service_is_ready():
            return 'Gripper service is unavailable.'

        return None

    def handle_manual_pick(self, request, response):
        """Request a pick at the configured source pose."""
        return self._start_manual_operation(
            lambda: self.pick_place.pick_object(self._read_pose('pick')),
            response,
        )

    def handle_manual_place(self, request, response):
        """Request placement at the configured target pose."""
        return self._start_manual_operation(
            lambda: self.pick_place.place_object(self._read_pose('place')),
            response,
        )

    def handle_manual_open_gripper(self, request, response):
        """Request opening through the same guards as a robot movement."""
        return self._start_manual_operation(
            lambda: self._operate_manual_gripper(closed=False),
            response,
        )

    def handle_manual_close_gripper(self, request, response):
        """Request closing through the same guards as a robot movement."""
        return self._start_manual_operation(
            lambda: self._operate_manual_gripper(closed=True),
            response,
        )

    def _operate_manual_gripper(self, *, closed: bool) -> Future:
        """Keep the pick/place holding state consistent with manual commands."""
        operation = (
            self.gripper.activate_tool if closed
            else self.gripper.deactivate_tool
        )
        result = operation()
        if isinstance(result, OperationResult):
            command_future = Future()
            command_future.set_result(result)
        elif isinstance(result, Future):
            command_future = result
        else:
            raise TypeError('Gripper must return Future or OperationResult.')

        completed = Future()

        def on_done(future):
            try:
                result = future.result()
                if not isinstance(result, OperationResult):
                    raise TypeError('Gripper Future must contain OperationResult.')

                if result.success:
                    # Closed means "may hold an object", not verified grasping.
                    # Record the real command outcome even after a cancel request.
                    self.pick_place.holding_object = closed

                # Update holding state BEFORE releasing the shared execution slot.
                completed.set_result(result)
            except Exception as error:
                # The common completion handler logs errors and releases the slot.
                completed.set_exception(error)

        command_future.add_done_callback(on_done)
        return completed

    def _start_manual_operation(self, operation, response):
        """Accept a manual operation using the shared execution lock."""
        with self._workflow_lock:
            rejection_reason = self._check_preconditions()

            if rejection_reason is not None:
                response.success = False
                response.message = rejection_reason
                return response

            self._cancel_requested.clear()
            self._workflow_running = True

        try:
            # Start outside the lock: completion callbacks may acquire it.
            result = operation()

            if isinstance(result, OperationResult):
                future = Future()
                future.set_result(result)
            elif isinstance(result, Future):
                future = result
            else:
                raise TypeError(
                    'Manual operation must return Future or OperationResult.'
                )

            future.add_done_callback(self._operation_done_callback)
        except Exception as error:
            with self._workflow_lock:
                self._workflow_running = False

            response.success = False
            response.message = f'Could not start manual operation: {error}'
            self.get_logger().error(response.message)
            return response

        response.success = True
        response.message = 'Manual operation accepted.'
        return response

    # Helper-Method for shared pose Parameters
    def _subscribe_to_detections(self):
        """Listen for parts when the detection message package is installed."""
        try:
            from depalletizing_msgs.msg import DetectedPartArray
        except ImportError:
            self.get_logger().warning(
                'depalletizing_msgs is not installed. '
                '/start_depalletizing keeps using the configured pick pose.'
            )
            return
        self.create_subscription(
            DetectedPartArray,
            '/detected_parts',
            self._on_detected_parts,
            10,
        )

    def _on_detected_parts(self, message):
        """Store the latest complete list of parts in view."""
        with self._detections_lock:
            self._latest_parts = tuple(message.parts)

    def _plan_detected_part(self, part, pick_pose):
        """Reject a part that does not fit, or return its place route."""
        result, place_pose, route = plan_placement(
            part,
            pick_pose,
            self._read_pose('place'),
            slot_yaw=self.get_parameter('slot_yaw').value,
            slot_length=self.get_parameter('slot_length').value,
            slot_width=self.get_parameter('slot_width').value,
            approach_height=self.get_parameter('approach_height').value,
            clearance=self.get_parameter('transport_clearance').value,
            gripper_max_opening=self.get_parameter('gripper_max_opening').value,
        )
        if not result.success:
            return result
        reach = check_pick_and_place(
            pick_pose, place_pose, route, self.get_parameter('approach_height').value,
        )
        if not reach.success:
            return reach
        return place_pose, route

    def _current_parts(self):
        """Return the most recent detection, or an empty view."""
        with self._detections_lock:
            parts = self._latest_parts
        return () if parts is None else parts

    def _read_pose(self, prefix: str) -> RobotPose:
        """Read a configured pick or place pose."""
        return RobotPose(
            x=self.get_parameter(f'{prefix}_x').value,
            y=self.get_parameter(f'{prefix}_y').value,
            z=self.get_parameter(f'{prefix}_z').value,
            r=self.get_parameter(f'{prefix}_r').value,
        )

    def _read_transport_waypoints(self) -> tuple[RobotPose, ...]:
        """Parse and validate every configured transport pose before picking."""
        values = self.get_parameter('transport_waypoints').value
        # An empty YAML list ("[]") cannot be typed by ROS and arrives as NOT_SET.
        if values is None:
            values = []
        if not isinstance(values, (list, tuple, array)):
            raise RuntimeError('transport_waypoints must be a numeric list.')
        if len(values) % 4:
            raise RuntimeError(
                'transport_waypoints must contain groups of four: x, y, z, r.'
            )
        if any(
            isinstance(value, bool)
            or not isinstance(value, (int, float))
            or not math.isfinite(value)
            for value in values
        ):
            raise RuntimeError('transport_waypoints must contain finite numbers.')

        poses = []
        for index in range(0, len(values), 4):
            pose = RobotPose(*(float(v) for v in values[index:index + 4]))
            violations = self._workspace_limits.violations(pose)
            if violations:
                raise RuntimeError(
                    f'transport_waypoints pose {index // 4 + 1}: '
                    + '; '.join(violations)
                )
            poses.append(pose)
        return tuple(poses)

    def handle_start_service(self, request, response):
        """Accept a workflow request without blocking for its completion."""

        with self._workflow_lock:
            rejection_reason = self._check_preconditions()

            if rejection_reason is not None:
                response.success = False
                response.message = rejection_reason
                return response

            self._cancel_requested.clear()
            self._workflow_running = True

        try:

            place_pose = self._read_pose('place')
            # Snapshot and validate the whole route before the first movement.
            transport_poses = self._read_transport_waypoints()
            with self._detections_lock:
                detections_available = self._latest_parts is not None

            if detections_available:
                # Pick positions come from the camera. Each part gets its own
                # slot angle and raised route. The drop position stays fixed.
                workflow_future = DetectionCycle(
                    execute_one=self.workflow.execute_pick_and_place,
                    latest_parts=self._current_parts,
                    place_pose=place_pose,
                    is_cancelled=self._cancel_requested.is_set,
                    transport_waypoints=transport_poses,
                    plan_part=self._plan_detected_part,
                ).run()
            else:
                pick_pose = self._read_pose('pick')
                reach = check_pick_and_place(
                    pick_pose, place_pose, transport_poses,
                    self.get_parameter('approach_height').value,
                )
                if not reach.success:
                    raise RuntimeError(reach.message)
                workflow_future = self.workflow.execute_pick_and_place(
                    pick_pose,
                    place_pose,
                    transport_waypoints=transport_poses,
                )

            workflow_future.add_done_callback(
                self._operation_done_callback
            )

        except Exception as exc:
            with self._workflow_lock:
                self._workflow_running = False

            self.get_logger().error(
                f"Could not start workflow: {exc}"
            )

            response.success = False
            response.message = f"Workflow could not start: {exc}"
            return response

        response.success = True
        response.message = "Depalletizing workflow accepted and started."

        self.get_logger().info(response.message)

        return response

    def _operation_done_callback(self, future):
        """Handle completion of a workflow or manual operation."""
        try:
            result = future.result()

            if not isinstance(result, OperationResult):
                raise TypeError(
                    'Operation must return an OperationResult.'
                )

            if result.success:
                self.get_logger().info(
                    f'Operation completed: {result.message}'
                )
            else:
                self.get_logger().error(
                    f'Operation failed: {result.message}'
                )

        except Exception as exc:
            self.get_logger().error(
                f'Operation completion error: {exc}'
            )

        finally:
            with self._workflow_lock:
                self._workflow_running = False

    def shutdown_with_cancel(self, executor, timeout_sec: float = 5.0) -> bool:
        """Request cancellation and process replies before destroying ROS entities."""
        if not math.isfinite(timeout_sec) or timeout_sec < 0.0:
            raise ValueError('Shutdown timeout must be finite and non-negative.')

        with self._workflow_lock:
            self._shutdown_requested.set()
            self._cancel_requested.set()
            active = self._workflow_running or self.robot.is_busy

        if active:
            try:
                # Keep ROS alive for this request and any late goal acceptance.
                self.robot.cancel_current_goal()
            except Exception as error:
                self.get_logger().error(f'Shutdown cancellation failed: {error}')

        deadline = time.monotonic() + timeout_sec
        while True:
            with self._workflow_lock:
                active = self._workflow_running or self.robot.is_busy
            if not active:
                return True
            remaining = deadline - time.monotonic()
            if remaining <= 0.0 or not rclpy.ok():
                break
            try:
                # Continue processing terminal movement results and gripper replies.
                executor.spin_once(timeout_sec=min(0.1, remaining))
            except ExternalShutdownException:
                break
            except Exception as error:
                self.get_logger().error(f'Shutdown response processing failed: {error}')
                break

        # Never report a bounded wait as proof that physical motion has stopped.
        self.get_logger().warning(
            'Shutdown wait ended with an active or uncertain operation. '
            'Robot standstill is not confirmed.'
        )
        return False


def main(args=None):
    # Default ROS signal handlers shut down the context before we can cancel.
    # Our handlers only set an event; ROS work happens in the normal main loop.
    stop_requested = threading.Event()
    previous_handlers = {}
    node = None
    executor = None
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    try:
        for signum in (signal.SIGINT, signal.SIGTERM):
            previous_handlers[signum] = signal.signal(
                signum, lambda _signum, _frame: stop_requested.set(),
            )
        node = DepalletizingMainNode()
        executor = MultiThreadedExecutor()
        executor.add_node(node)
        while rclpy.ok() and not stop_requested.is_set():
            executor.spin_once(timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if node is not None and executor is not None:
                node.shutdown_with_cancel(executor)
        finally:
            try:
                if executor is not None:
                    executor.shutdown(timeout_sec=1.0)
            finally:
                try:
                    if node is not None:
                        node.destroy_node()
                finally:
                    rclpy.try_shutdown()
                    for signum, handler in previous_handlers.items():
                        signal.signal(signum, handler)


if __name__ == '__main__':
    main()
