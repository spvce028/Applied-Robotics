"""Exercise live camera snapshots through the real workflow and fake hardware."""

from pathlib import Path
import threading
import time
from types import SimpleNamespace
import uuid

import pytest

pytest.importorskip('depalletizing_msgs.msg._detected_part')
pytest.importorskip('rclpy.node')
pytest.importorskip('dobot_msgs.action')
yaml = pytest.importorskip('yaml')

from depalletizing_msgs.msg import DetectedPart, DetectedPartArray  # noqa: E402
import rclpy  # noqa: E402
from rclpy.action import GoalResponse  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

from depalletizing_pick_place.camera.camera_scene import load_camera_scene  # noqa: E402
from depalletizing_pick_place.simulation.fake_gripper_service import (  # noqa: E402
    FakeGripperService,
)
from depalletizing_pick_place.simulation.fake_ptp_action_server import (  # noqa: E402
    FakePTPActionServer,
)
from depalletizing_pick_place.main_node import DepalletizingMainNode  # noqa: E402
from depalletizing_pick_place.camera.simulated_camera import SimulatedCamera  # noqa: E402


ROOT = Path(__file__).resolve().parents[1]


def wait_for(predicate, timeout=10.0):
    """Allow the background executor to deliver messages within a bounded wait."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return
        threading.Event().wait(0.01)
    raise AssertionError('Timed out waiting for the camera/workflow graph')


@pytest.fixture
def camera_workflow():
    """Keep every control endpoint and camera topic inside a unique test graph."""
    prefix = '/camera_workflow_' + uuid.uuid4().hex
    args = ['--ros-args', '-r', f'__ns:={prefix}']
    for name in (
        '/PTP_action', '/start_depalletizing', '/confirm_homing',
        '/cancel_depalletizing', '/reset_fault', '/manual/pick', '/manual/place',
        '/manual/open_gripper', '/manual/close_gripper', '/detected_parts',
        '/scene_parts', '/camera_markers', '/detected_part_markers', '/tf_static',
    ):
        args.extend(['-r', f'{name}:={prefix}{name}'])
    rclpy.init(args=args)
    executor = MultiThreadedExecutor(num_threads=6)
    nodes, goals = [], []
    goal_lock = threading.Lock()
    thread = None
    main = None

    class ObservedPTP(FakePTPActionServer):
        """Record actual accepted action goals, retaining packaged fake execution."""

        def goal_callback(self, request):
            response = super().goal_callback(request)
            if response == GoalResponse.ACCEPT:
                with goal_lock:
                    goals.append((tuple(request.target_pose), request.motion_type))
            return response

    def observe_goals():
        with goal_lock:
            return list(goals)

    def add(node):
        nodes.append(node)
        executor.add_node(node)
        return node

    try:
        server = add(ObservedPTP(movement_duration=0.04, feedback_interval=0.005))
        gripper_name = prefix + '/gripper'
        gripper = add(FakeGripperService(service_name=gripper_name, response_delay=0.01))
        config = yaml.safe_load((ROOT / 'config/simulation.yaml').read_text())
        values = config['depalletizing_main_node']['ros__parameters']
        values['gripper_service_name'] = gripper_name
        main = add(DepalletizingMainNode(parameter_overrides=[
            Parameter(name, value=value) for name, value in values.items()
        ]))
        camera = add(SimulatedCamera(parameter_overrides=[
            Parameter('scene_file', value=str(ROOT / 'config/scene.yaml')),
            Parameter('scene_source', value='topic'),
            Parameter('publish_rate', value=20.0),
        ]))
        caller = add(rclpy.create_node('camera_workflow_caller'))
        publisher = caller.create_publisher(DetectedPartArray, prefix + '/scene_parts', 10)
        scene = load_camera_scene(ROOT / 'config/scene.yaml')
        # This test publisher represents Area A's full available-object snapshot.
        # It is deliberately explicit; jaw state does not infer a physical pick.
        active_parts = [()]

        def publish():
            message = DetectedPartArray()
            message.header.frame_id = 'base_link'
            message.header.stamp = caller.get_clock().now().to_msg()
            message.parts = [DetectedPart(**vars(part), confidence=1.0)
                             for part in active_parts[0]]
            publisher.publish(message)

        caller.create_timer(0.05, publish)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        wait_for(lambda: main.robot.server_is_ready() and main.gripper.service_is_ready())
        wait_for(lambda: publisher.get_subscription_count() == 1)

        def set_scene(parts):
            active_parts[0] = tuple(parts)
            expected = [(part.id, part.x, part.y, part.z, part.yaw) for part in parts]

            def arrived():
                with main._detections_lock:
                    latest = main._latest_parts
                    return latest is not None and [
                        (part.id, part.x, part.y, part.z, part.yaw) for part in latest
                    ] == expected

            wait_for(arrived)

        def call(name):
            client = caller.create_client(Trigger, prefix + name)
            try:
                assert client.wait_for_service(timeout_sec=5.0)
                future = client.call_async(Trigger.Request())
                wait_for(future.done)
                return future.result()
            finally:
                caller.destroy_client(client)

        yield SimpleNamespace(main=main, server=server, gripper=gripper, camera=camera,
                              values=values, scene=scene, set_scene=set_scene,
                              call=call, goals=observe_goals)
    finally:
        if main is not None and thread is not None:
            try:
                main.handle_cancel_service(Trigger.Request(), Trigger.Response())
                wait_for(lambda: not main._workflow_running and not main.robot.is_busy, 2.0)
            except Exception:
                pass
        executor.shutdown(timeout_sec=2.0)
        if thread is not None:
            thread.join(timeout=2.0)
        for node in reversed(nodes):
            node.destroy_node()
        rclpy.try_shutdown()


def test_camera_poses_drive_two_real_pick_place_cycles(camera_workflow):
    """Use camera XYZ/yaw for picks, align both parts, and release at the drop."""
    graph = camera_workflow
    graph.set_scene(graph.scene.parts)
    assert not graph.call('/start_depalletizing').success
    assert graph.goals() == []
    assert graph.call('/confirm_homing').success
    assert graph.call('/start_depalletizing').success
    wait_for(lambda: not graph.main._workflow_running)
    assert graph.main.workflow.status == 'completed'
    assert not graph.main.pick_place.holding_object
    assert not graph.gripper.is_closed
    assert graph.gripper.requests == [
        ('open', graph.values['keep_compressor_running']),
        ('close', graph.values['keep_compressor_running']),
        ('open', graph.values['keep_compressor_running']),
    ] * 2
    # Check actual MOVL descent goals, not a call to a mocked workflow.
    goals = graph.goals()
    pick_indices = []
    for part in graph.scene.parts:
        expected = (part.x, part.y, part.z, part.yaw)
        indices = [index for index, (pose, mode) in enumerate(goals)
                   if mode == 2 and pose == pytest.approx(expected)]
        assert len(indices) == 1
        pick_indices.extend(indices)
    assert pick_indices == sorted(pick_indices)
    assert not any(pose == pytest.approx((200.0, 0.0, 50.0, 15.0))
                   for pose, _ in goals)
    place = (graph.values['place_x'], graph.values['place_y'],
             graph.values['place_z'], 0.0)
    assert sum(mode == 2 and pose == pytest.approx(place) for pose, mode in goals) == 2
    # Explicitly model an emptied scene; repeated static detections are not removal.
    graph.set_scene(())


def test_observed_empty_scene_does_not_use_fixed_pick(camera_workflow):
    """An actual empty camera observation starts no robot or gripper operation."""
    graph = camera_workflow
    graph.set_scene(())
    assert graph.call('/confirm_homing').success
    assert graph.call('/start_depalletizing').success
    wait_for(lambda: not graph.main._workflow_running)
    assert graph.goals() == []
    assert graph.gripper.requests == []


def test_camera_workflow_cancellation_prevents_gripping(camera_workflow):
    """Cancel an active fake action before reaching the camera-derived pick."""
    graph = camera_workflow
    graph.set_scene(graph.scene.parts)
    graph.server.movement_duration = 0.5
    assert graph.call('/confirm_homing').success
    assert graph.call('/start_depalletizing').success
    wait_for(lambda: graph.main.robot.is_busy)
    assert graph.call('/cancel_depalletizing').success
    wait_for(lambda: not graph.main._workflow_running and not graph.main.robot.is_busy)
    assert graph.main.workflow.status == 'cancelled'
    assert graph.gripper.requests == []
