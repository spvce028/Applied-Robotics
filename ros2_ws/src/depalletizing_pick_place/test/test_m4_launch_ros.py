"""Exercise the installed combined M4 launch using ROS and packaged fake hardware."""

import math
import os
from pathlib import Path
import signal
import subprocess
import time
from types import SimpleNamespace
import uuid

import pytest
import yaml

pytest.importorskip('depalletizing_msgs.msg._detected_part')
pytest.importorskip('rclpy.node')
pytest.importorskip('dobot_msgs.action')

from ament_index_python.packages import get_package_share_directory  # noqa: E402
from depalletizing_msgs.msg import DetectedPart, DetectedPartArray  # noqa: E402
from dobot_msgs.action import PointToPoint  # noqa: E402
from geometry_msgs.msg import TransformStamped  # noqa: E402
from rcl_interfaces.msg import ParameterType  # noqa: E402
from rcl_interfaces.srv import GetParameters  # noqa: E402
import rclpy  # noqa: E402
from rclpy.time import Time  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener  # noqa: E402
from visualization_msgs.msg import Marker, MarkerArray  # noqa: E402

from depalletizing_pick_place.camera.camera_scene import load_camera_scene  # noqa: E402


ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def m4_scene(tmp_path):
    """Use geometry deliberately different from both the default scene and M3 YAML."""
    data = yaml.safe_load((ROOT / 'config/scene.yaml').read_text())
    data['camera'].update(x=211.5, y=-21.6, z=400.0, roll=0.0, pitch=90.0,
                          yaw=0.0, fov_h=69.0, fov_v=42.0)
    data['pallet'].update(z=0.0, height=10.0)
    data['parts_by_tag'] = {
        '3': dict(length=47.8, width=15.8, height=20.9),
        '4': dict(length=63.8, width=15.8, height=20.9),
    }
    data['parts'] = [dict(tag='3', x=195.0, y=-35.0, yaw=20.0),
                     dict(tag='4', x=244.0, y=5.0, yaw=-35.0)]
    data['shredder'].update(x=170.0, y=-120.0, z=5.0, height=75.0,
                            yaw=30.0, slot_length=75.0, slot_width=30.0)
    data['gripper']['max_opening'] = 24.0
    data['placement']['tool_offset_base'] = {'x': 2.0, 'y': -3.0, 'z': 10.0}
    path = tmp_path / 'shared scene.yaml'
    path.write_text(yaml.safe_dump(data))
    return path, data


@pytest.fixture
def m4_graph(request, tmp_path, m4_scene):
    """Launch installed executables in an isolated domain without GUI or hardware."""
    domain = 100 + uuid.uuid4().int % 70
    environment = dict(os.environ, ROS_DOMAIN_ID=str(domain), RCUTILS_COLORIZED_OUTPUT='0')
    path, data = m4_scene
    motion = yaml.safe_load((ROOT / 'config/simulation.yaml').read_text())
    # The old M3 route contains x=250, outside this M4 workspace. The shared
    # launch must clear that obsolete route while retaining the other settings.
    motion['depalletizing_main_node']['ros__parameters']['workspace_x_max'] = 249.0
    motion_path = tmp_path / 'motion settings.yaml'
    motion_path.write_text(yaml.safe_dump(motion))
    log_path = tmp_path / 'm4-launch.log'
    process = None
    node = None
    listener = None
    initialized = False
    messages, markers, feedback = [], [], []

    def stop():
        if process is not None and process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=20.0)
            except subprocess.TimeoutExpired as error:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5.0)
                raise AssertionError('M4 launch did not shut down cleanly') from error

    try:
        rclpy.init(domain_id=domain)
        initialized = True
        node = rclpy.create_node('m4_launch_observer')
        buffer = Buffer()
        listener = TransformListener(buffer, node)
        node.create_subscription(DetectedPartArray, '/detected_parts', messages.append, 10)
        node.create_subscription(MarkerArray, '/detected_part_markers', markers.append, 10)
        node.create_subscription(
            PointToPoint.Impl.FeedbackMessage, '/PTP_action/_action/feedback',
            lambda message: feedback.append(tuple(message.feedback.current_pose)), 100)
        with log_path.open('w') as log:
            process = subprocess.Popen(
                ['ros2', 'launch', 'depalletizing_pick_place', 'm4.launch.py',
                 'simulation:=true', 'camera:=sim', 'use_rviz:=false',
                 f'scene_file:={path}', f'config:={motion_path}',
                 *getattr(request, 'param', [])],
                env=environment, stdout=log, stderr=subprocess.STDOUT,
                start_new_session=True,
            )

            def wait(predicate, timeout=10.0):
                deadline = time.monotonic() + timeout
                while time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.02)
                    if predicate():
                        return
                raise AssertionError('Timed out waiting for M4: ' + log_path.read_text())

            def call(service_type, name, request_message):
                client = node.create_client(service_type, name)
                try:
                    assert client.wait_for_service(timeout_sec=15.0), log_path.read_text()
                    future = client.call_async(request_message)
                    wait(future.done)
                    return future.result()
                finally:
                    node.destroy_client(client)

            def trigger(name):
                return call(Trigger, name, Trigger.Request())

            def parameters(owner, names):
                reply = call(GetParameters, f'/{owner}/get_parameters',
                             GetParameters.Request(names=names))
                return dict(zip(names, reply.values))

            # Service availability does not issue a motion or confirm homing.
            client = node.create_client(Trigger, '/start_depalletizing')
            assert client.wait_for_service(timeout_sec=20.0), log_path.read_text()
            node.destroy_client(client)
            yield SimpleNamespace(
                node=node, buffer=buffer, wait=wait, trigger=trigger, parameters=parameters,
                messages=messages, markers=markers, feedback=feedback, log=log_path,
                process=process, stop=stop, scene_file=path, scene_data=data,
            )
    finally:
        try:
            stop()
        finally:
            if listener is not None:
                listener.unregister()
            if node is not None:
                node.destroy_node()
            if initialized:
                rclpy.try_shutdown()


def test_installed_m4_files_and_shared_startup_configuration(m4_graph):
    """Start the real node graph, resolve TF and inspect its shared scene parameters."""
    graph = m4_graph
    share = Path(get_package_share_directory('depalletizing_pick_place'))
    assert (share / 'launch/m4.launch.py').is_file()
    assert (share / 'config/m4.rviz').is_file()
    graph.wait(lambda: graph.messages and graph.markers)
    expected_nodes = {'depalletizing_main_node', 'fake_ptp_action_server',
                      'fake_gripper_service', 'simulated_camera', 'camera_visualization',
                      'scene_visualization', 'base_link_static_tf'}
    graph.wait(lambda: expected_nodes <= set(graph.node.get_node_names()))
    values = graph.parameters('depalletizing_main_node', [
        'place_x', 'place_y', 'place_z', 'place_r', 'slot_yaw',
        'slot_length', 'slot_width', 'gripper_max_opening',
    ])
    expected = dict(place_x=172.0, place_y=-123.0, place_z=90.0, place_r=30.0,
                    slot_yaw=30.0, slot_length=75.0, slot_width=30.0, gripper_max_opening=24.0)
    for name, value in values.items():
        assert value.type == ParameterType.PARAMETER_DOUBLE
        assert value.double_value == pytest.approx(expected[name])
    for owner in ('simulated_camera', 'camera_visualization'):
        value = graph.parameters(owner, ['scene_file'])['scene_file']
        assert value.string_value == str(graph.scene_file.resolve())
    limits = graph.parameters('depalletizing_main_node', ['workspace_x_max'])
    assert limits['workspace_x_max'].double_value == 249.0
    route = graph.parameters('depalletizing_main_node', ['transport_waypoints'])
    assert not route['transport_waypoints'].double_array_value
    assert 'transport_waypoints pose 3' not in graph.log.read_text()
    graph.wait(lambda: graph.buffer.can_transform('magician_base_link', 'camera_link', Time()))
    camera = graph.buffer.lookup_transform('base_link', 'camera_link', Time()).transform
    assert (camera.translation.x, camera.translation.y, camera.translation.z) == pytest.approx(
        (0.2115, -0.0216, 0.4))
    assert graph.node.count_publishers('/tf_static') == 2
    assert graph.messages[-1].header.frame_id == 'base_link'
    assert [part.x for part in graph.messages[-1].parts] == [195.0, 244.0]
    assert graph.feedback == []
    assert not graph.trigger('/start_depalletizing').success
    assert 'Sending Dobot movement goal' not in graph.log.read_text()


def test_launched_workflow_uses_camera_picks_and_scene_drop_pose(m4_graph):
    """Observe actual action feedback for both detected picks and the shared drop target."""
    graph = m4_graph
    graph.wait(lambda: graph.messages and len(graph.messages[-1].parts) == 2)
    assert graph.trigger('/confirm_homing').success
    assert graph.trigger('/start_depalletizing').success
    graph.wait(lambda: 'Placed 2 part(s). No parts left.' in graph.log.read_text(), timeout=75.0)
    for part in load_camera_scene(graph.scene_file).parts:
        assert any(pose == pytest.approx((part.x, part.y, part.z, part.yaw))
                   for pose in graph.feedback)
    assert any(pose == pytest.approx((172.0, -123.0, 90.0, 30.0))
               for pose in graph.feedback)
    log = graph.log.read_text()
    assert log.count('close (mode=success)') == 2
    assert log.count('open (mode=success)') == 2
    assert graph.process.poll() is None


def test_cancel_stops_the_launched_workflow_before_gripping(m4_graph):
    """Cancel the first fake movement through the existing main-node service."""
    graph = m4_graph
    graph.wait(lambda: graph.messages)
    assert graph.trigger('/confirm_homing').success
    assert graph.trigger('/start_depalletizing').success
    graph.wait(lambda: graph.feedback)
    assert graph.trigger('/cancel_depalletizing').success
    graph.wait(lambda: 'Operation failed:' in graph.log.read_text())
    log = graph.log.read_text()
    assert 'Fake PTP cancellation accepted' in log
    assert 'close (mode=' not in log
    assert 'open (mode=' not in log


def test_shutdown_removes_camera_and_action_publishers(m4_graph):
    """Stop the complete launch and wait for its ROS publishers to disappear."""
    graph = m4_graph
    graph.wait(lambda: graph.messages)
    graph.stop()
    assert graph.process.poll() is not None
    graph.wait(lambda: graph.node.count_publishers('/detected_parts') == 0
               and graph.node.count_publishers('/tf_static') == 0
               and graph.node.count_publishers('/PTP_action/_action/feedback') == 0)


@pytest.mark.parametrize('m4_graph', [['scene_source:=topic']], indirect=True)
def test_topic_scene_updates_have_no_yaml_fallback(m4_graph):
    """Wire live scene snapshots without adding an Area A scene owner to production."""
    graph = m4_graph
    publisher = graph.node.create_publisher(DetectedPartArray, '/scene_parts', 10)
    graph.wait(lambda: publisher.get_subscription_count() == 1)
    # Service readiness does not imply that DDS has matched all topic endpoints.
    graph.wait(lambda: graph.node.count_subscribers('/detected_parts') >= 3
               and graph.node.count_publishers('/detected_part_markers') == 1)
    deadline = time.monotonic() + 0.3
    while time.monotonic() < deadline:
        rclpy.spin_once(graph.node, timeout_sec=0.02)
    assert graph.messages == []
    assert graph.feedback == []

    def send(parts):
        value = DetectedPartArray()
        value.header.frame_id = 'base_link'
        value.header.stamp = graph.node.get_clock().now().to_msg()
        value.parts = [DetectedPart(**vars(part), confidence=1.0) for part in parts]
        publisher.publish(value)

    # Model the live scene source's heartbeat. One volatile snapshot can expire
    # during discovery/scheduling on an emulated Docker host before markers arrive.
    parts = list(load_camera_scene(graph.scene_file).parts)
    timer = graph.node.create_timer(0.1, lambda: send(parts))
    try:
        send(parts)
        graph.wait(lambda: graph.messages and len(graph.messages[-1].parts) == 2
                   and any(marker.action == Marker.ADD for message in graph.markers
                           for marker in message.markers))
        marker_count = len(graph.markers)
        parts.clear()
        send(parts)
        graph.wait(lambda: graph.messages[-1].parts == []
                   and any(marker.action == Marker.DELETE
                           for message in graph.markers[marker_count:]
                           for marker in message.markers))
    finally:
        graph.node.destroy_timer(timer)
        graph.node.destroy_publisher(publisher)


@pytest.mark.parametrize('m4_graph', [[
    'base_offset_x_mm:=12', 'base_offset_yaw_deg:=10', 'publish_camera_tf:=false',
]], indirect=True)
def test_frame_options_forward_and_external_camera_tf_has_one_owner(m4_graph):
    """Forward base settings and let an external node own the camera transform."""
    graph = m4_graph
    graph.wait(lambda: graph.messages)
    graph.wait(lambda: graph.buffer.can_transform('magician_base_link', 'base_link', Time()))
    base = graph.buffer.lookup_transform('magician_base_link', 'base_link', Time()).transform
    assert base.translation.x == pytest.approx(0.012)
    assert base.rotation.z == pytest.approx(math.sin(math.radians(5.0)))
    assert graph.node.count_publishers('/tf_static') == 1
    assert not graph.buffer.can_transform('base_link', 'camera_link', Time())
    external = StaticTransformBroadcaster(graph.node)
    value = TransformStamped()
    value.header.frame_id = 'base_link'
    value.child_frame_id = 'camera_link'
    value.header.stamp = graph.node.get_clock().now().to_msg()
    value.transform.translation.x = 0.2115
    value.transform.translation.y = -0.0216
    value.transform.translation.z = 0.4
    value.transform.rotation.y = math.sqrt(0.5)
    value.transform.rotation.w = math.sqrt(0.5)
    external.sendTransform(value)
    graph.wait(lambda: graph.buffer.can_transform('base_link', 'camera_link', Time()))
    assert graph.node.count_publishers('/tf_static') == 2


@pytest.mark.parametrize('argument, message', [
    ('camera:=real', 'real detector is not implemented'),
    ('simulation:=false', 'hardware integration is pending'),
    ('base_offset_z_mm:=nan', 'base_offset_z_mm must be a finite number'),
    ('scene_file:=/missing/m4-scene.yaml', 'Cannot read scene_file'),
])
def test_invalid_m4_settings_fail_before_nodes_start(argument, message):
    """Report unsupported modes and invalid inputs without launching partial stacks."""
    domain = 100 + uuid.uuid4().int % 70
    result = subprocess.run(
        ['ros2', 'launch', 'depalletizing_pick_place', 'm4.launch.py',
         'use_rviz:=false', argument],
        env=dict(os.environ, ROS_DOMAIN_ID=str(domain)),
        capture_output=True, text=True, timeout=20.0,
    )
    log = result.stdout + result.stderr
    assert result.returncode != 0, log
    assert message in log
    assert 'process started with pid' not in log
