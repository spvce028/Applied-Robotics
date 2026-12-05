"""Exercise the camera nodes with real ROS messages in a built workspace."""

from pathlib import Path
import time
import uuid

import pytest

pytest.importorskip('depalletizing_msgs.msg._detected_part')
pytest.importorskip('rclpy.node')

from depalletizing_msgs.msg import DetectedPart, DetectedPartArray  # noqa: E402
import rclpy  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from visualization_msgs.msg import Marker, MarkerArray  # noqa: E402

from depalletizing_pick_place.camera.camera_scene import load_camera_scene  # noqa: E402
from depalletizing_pick_place.visualization.camera_visualization import (  # noqa: E402
    CameraVisualization, to_ros_marker,
)
from depalletizing_pick_place.visualization.camera_markers import camera_markers  # noqa: E402
from depalletizing_pick_place.camera.simulated_camera import SimulatedCamera  # noqa: E402


SCENE = Path(__file__).resolve().parents[1] / 'config/scene.yaml'


def test_installed_camera_entry_points_and_configuration():
    """Resolve executables and data through installed ROS/Python package metadata."""
    from importlib.metadata import distribution

    from ament_index_python.packages import get_package_share_directory

    installed = distribution('depalletizing_pick_place')
    for name in ('depalletizing_node', 'simulated_camera', 'camera_visualization',
                 'fake_ptp_action_server', 'fake_gripper_service',
                 'm2_lab_test', 'm3_lab_test'):
        entries = [entry for entry in installed.entry_points
                   if entry.group == 'console_scripts' and entry.name == name]
        assert len(entries) == 1
        assert callable(entries[0].load())
    share = Path(get_package_share_directory('depalletizing_pick_place'))
    assert (share / 'config/scene.yaml').is_file()
    assert (share / 'config/camera.rviz').is_file()


@pytest.fixture
def graph():
    """Remap every camera topic and TF so no external system consumes tests."""
    prefix = '/camera_test_' + uuid.uuid4().hex
    args = ['--ros-args']
    for topic in ('/detected_parts', '/scene_parts', '/camera_markers',
                  '/detected_part_markers', '/tf_static'):
        args.extend(['-r', f'{topic}:={prefix}{topic}'])
    rclpy.init(args=args)
    executor = SingleThreadedExecutor()
    nodes = []

    def add(cls, **values):
        overrides = [Parameter('scene_file', value=str(SCENE))]
        overrides.extend(Parameter(name, value=value) for name, value in values.items())
        node = cls(parameter_overrides=overrides)
        nodes.append(node)
        executor.add_node(node)
        return node

    caller = rclpy.create_node('camera_test_observer')
    nodes.append(caller)
    executor.add_node(caller)

    def wait(predicate, timeout=5.0):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.01)
            if predicate():
                return
        raise AssertionError('Timed out waiting for camera ROS traffic')

    try:
        yield add, caller, executor, wait
    finally:
        executor.shutdown()
        for node in reversed(nodes):
            node.destroy_node()
        rclpy.try_shutdown()


def test_yaml_publisher_and_visualization_exchange_real_messages(graph):
    """Observe generated messages and rendered marker messages end to end."""
    add, caller, _, wait = graph
    received, detected_markers, fov = [], [], []
    caller.create_subscription(DetectedPartArray, '/detected_parts', received.append, 10)
    caller.create_subscription(MarkerArray, '/detected_part_markers', detected_markers.append, 10)
    caller.create_subscription(MarkerArray, '/camera_markers', fov.append, 10)
    add(CameraVisualization)
    add(SimulatedCamera, publish_rate=20.0)
    wait(lambda: received and detected_markers and fov)
    scene = load_camera_scene(SCENE)
    assert received[-1].header.frame_id == 'base_link'
    assert [part.id for part in received[-1].parts] == [part.id for part in scene.parts]
    assert received[-1].parts[0].z == pytest.approx(scene.parts[0].z)
    assert len(detected_markers[-1].markers) == 3 * len(scene.parts)
    assert all(m.header.frame_id == 'base_link' for m in detected_markers[-1].markers)
    assert all(m.lifetime.sec == 2 for m in detected_markers[-1].markers)
    assert all(m.header.frame_id == 'camera_link' for m in fov[-1].markers)
    assert any(m.type == Marker.LINE_LIST for m in fov[-1].markers)


def test_topic_updates_remove_parts_and_empty_views_clear_markers(graph):
    """The detector uses live complete snapshots rather than initial YAML parts."""
    add, caller, _, wait = graph
    received, markers = [], []
    caller.create_subscription(DetectedPartArray, '/detected_parts', received.append, 10)
    caller.create_subscription(MarkerArray, '/detected_part_markers', markers.append, 10)
    publisher = caller.create_publisher(DetectedPartArray, '/scene_parts', 10)
    add(CameraVisualization)
    camera = add(SimulatedCamera, scene_source='topic', publish_rate=20.0)
    wait(lambda: publisher.get_subscription_count() == 1)
    # No scene has arrived: do not fall back to YAML or manufacture an empty view.
    camera._publish()
    with pytest.raises(LookupError):
        camera._source.visible(camera._now())
    assert received == []
    scene = load_camera_scene(SCENE)

    def send(parts):
        message = DetectedPartArray()
        message.header.frame_id = 'base_link'
        message.header.stamp = caller.get_clock().now().to_msg()
        message.parts = [DetectedPart(**vars(part), confidence=1.0) for part in parts]
        publisher.publish(message)

    send(scene.parts)
    wait(lambda: received and len(received[-1].parts) == 2 and markers)
    send(scene.parts[1:])
    wait(lambda: received and len(received[-1].parts) == 1
         and any(m.action == Marker.DELETE for msg in markers for m in msg.markers))
    assert received[-1].parts[0].id == scene.parts[1].id
    markers.clear()
    send([])
    wait(lambda: received and received[-1].parts == []
         and any(m.action == Marker.DELETE for msg in markers for m in msg.markers))
    assert camera._source.visible(camera._now()) == ()


def test_marker_description_converts_to_standard_ros_fields():
    """The conversion keeps metre-scale geometry, quaternion and point list."""
    from builtin_interfaces.msg import Time
    specs = camera_markers(load_camera_scene(SCENE).camera)
    marker = to_ros_marker(specs[1], 'camera_link', Time(sec=10), lifetime=2.0)
    assert marker.type == Marker.LINE_LIST
    assert marker.action == Marker.ADD
    assert marker.pose.orientation.w == 1.0
    assert marker.scale.x == 0.002
    assert len(marker.points) == 16
    assert marker.lifetime.sec == 2


@pytest.mark.parametrize('bad_input', ['frame', 'stale', 'future', 'dimension'])
def test_invalid_scene_invalidates_old_view_and_fresh_input_recovers(graph, bad_input):
    """Receive invalid ROS messages without retaining a previously valid scene."""
    from rclpy.duration import Duration

    add, caller, _, wait = graph
    received = []
    caller.create_subscription(DetectedPartArray, '/detected_parts', received.append, 10)
    publisher = caller.create_publisher(DetectedPartArray, '/scene_parts', 10)
    camera = add(SimulatedCamera, scene_source='topic', publish_rate=20.0)
    scene = load_camera_scene(SCENE)
    wait(lambda: publisher.get_subscription_count() == 1)

    def message():
        value = DetectedPartArray()
        value.header.frame_id = 'base_link'
        value.header.stamp = caller.get_clock().now().to_msg()
        value.parts = [DetectedPart(**vars(part), confidence=1.0) for part in scene.parts]
        return value

    publisher.publish(message())
    wait(lambda: received and len(received[-1].parts) == 2)
    invalid = message()
    if bad_input == 'frame':
        invalid.header.frame_id = 'camera_link'
    elif bad_input == 'stale':
        invalid.header.stamp = (caller.get_clock().now() - Duration(seconds=3.0)).to_msg()
    elif bad_input == 'future':
        invalid.header.stamp = (caller.get_clock().now() + Duration(seconds=30.0)).to_msg()
    else:
        invalid.parts[0].width = -1.0
    publisher.publish(invalid)
    wait(lambda: camera._source._parts is None)
    with pytest.raises(LookupError):
        camera._source.visible(camera._now())
    # Recovery is demonstrated through the publisher and subscription, not a
    # direct call of _on_scene. A fresh empty observation is valid after failure.
    recovered = message()
    recovered.parts = []
    publisher.publish(recovered)
    wait(lambda: received[-1].parts == [])
    assert camera._source.visible(camera._now()) == ()


def test_source_expires_without_periodic_scene_updates(graph):
    """The ROS timer invalidates an old scene instead of treating it as empty."""
    add, caller, _, wait = graph
    received = []
    caller.create_subscription(DetectedPartArray, '/detected_parts', received.append, 10)
    publisher = caller.create_publisher(DetectedPartArray, '/scene_parts', 10)
    camera = add(SimulatedCamera, scene_source='topic', publish_rate=50.0,
                 scene_timeout=0.2)
    wait(lambda: publisher.get_subscription_count() == 1)
    message = DetectedPartArray()
    message.header.frame_id = 'base_link'
    message.header.stamp = caller.get_clock().now().to_msg()
    message.parts = [DetectedPart(**vars(part), confidence=1.0)
                     for part in load_camera_scene(SCENE).parts]
    publisher.publish(message)
    wait(lambda: received and len(received[-1].parts) == 2)
    wait(lambda: camera._source._parts is None)
    with pytest.raises(LookupError):
        camera._source.visible(camera._now())
    assert all(len(value.parts) == 2 for value in received)
