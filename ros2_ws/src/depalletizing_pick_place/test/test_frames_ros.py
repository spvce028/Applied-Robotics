"""Check the installed model and base-frame publisher through real ROS launch."""

import os
from pathlib import Path
import signal
import subprocess
import time
from types import SimpleNamespace
import uuid
import xml.etree.ElementTree as ET

import pytest

pytest.importorskip('rclpy.node')
pytest.importorskip('dobot_msgs.action')
pytest.importorskip('tf2_ros')

from ament_index_python.packages import get_package_share_directory  # noqa: E402
from geometry_msgs.msg import TransformStamped  # noqa: E402
import rclpy  # noqa: E402
from rclpy.time import Time  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402
from tf2_ros import Buffer, StaticTransformBroadcaster, TransformListener  # noqa: E402


def test_installed_urdf_separates_model_root_from_model_base():
    """Verify the fixed root/base relationship in the pinned DOBOT description."""
    model = Path(get_package_share_directory('dobot_description')) / 'model'
    result = subprocess.run(
        ['xacro', str(model / 'magician_standalone.urdf.xacro'),
         'DOF:=4', 'tool:=gripper', 'use_camera:=false'],
        check=True, capture_output=True, text=True, timeout=20,
    )
    robot = ET.fromstring(result.stdout)
    links = {link.attrib['name'] for link in robot.findall('link')}
    assert {'magician_root_link', 'magician_base_link'} <= links
    assert 'base_link' not in links
    joint = next(joint for joint in robot.findall('joint')
                 if joint.find('child').attrib['link'] == 'magician_base_link')
    assert joint.attrib['type'] == 'fixed'
    assert joint.find('parent').attrib['link'] == 'magician_root_link'
    origin = joint.find('origin')
    assert [float(value) for value in origin.attrib['xyz'].split()] == pytest.approx(
        [0.0, 0.0, 0.131305])
    assert [float(value) for value in origin.attrib['rpy'].split()] == [0.0, 0.0, 0.0]


@pytest.fixture
def launched_frames(request, tmp_path):
    """Start the installed fake-only launch in a separate ROS domain."""
    domain = 100 + uuid.uuid4().int % 70
    environment = dict(os.environ, ROS_DOMAIN_ID=str(domain))
    path = tmp_path / 'frames-launch.log'
    process = None
    node = None
    listener = None
    initialized = False
    try:
        with path.open('w') as log:
            process = subprocess.Popen(
                ['ros2', 'launch', 'depalletizing_pick_place',
                 'depalletizing.launch.py', 'simulation:=true', 'use_rviz:=false',
                 *request.param],
                env=environment, stdout=log, stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            rclpy.init(domain_id=domain)
            initialized = True
            node = rclpy.create_node('m4_frames_observer')
            buffer = Buffer()
            listener = TransformListener(buffer, node)
            start = node.create_client(Trigger, '/start_depalletizing')
            assert start.wait_for_service(timeout_sec=15.0), path.read_text()

            def wait(predicate, timeout=5.0):
                deadline = time.monotonic() + timeout
                while time.monotonic() < deadline:
                    assert process.poll() is None, path.read_text()
                    rclpy.spin_once(node, timeout_sec=0.02)
                    if predicate():
                        return
                raise AssertionError('Timed out waiting for TF: ' + path.read_text())

            yield SimpleNamespace(node=node, buffer=buffer, listener=listener, wait=wait,
                                  log=path)
    finally:
        if process is not None and process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=15.0)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=5.0)
        if listener is not None:
            listener.unregister()
        if node is not None:
            node.destroy_node()
        if initialized:
            rclpy.try_shutdown()


@pytest.mark.parametrize('launched_frames, translation, quaternion', [
    ([], (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
    ([
        'base_offset_x_mm:=125', 'base_offset_y_mm:=-250', 'base_offset_z_mm:=37.5',
        'base_offset_roll_deg:=90', 'base_offset_pitch_deg:=-30', 'base_offset_yaw_deg:=45',
    ], (0.125, -0.25, 0.0375),
     (0.7010573846499779, 0.09229595564125725, 0.4304593345768794, 0.560985526796931)),
], indirect=['launched_frames'], ids=['identity-default', 'configured-six-axis-offset'])
def test_launch_publishes_configured_transform(launched_frames, translation, quaternion):
    """Resolve the actual static transform and ensure startup issues no motion."""
    graph = launched_frames
    graph.wait(lambda: graph.buffer.can_transform('magician_base_link', 'base_link', Time()))
    stamped = graph.buffer.lookup_transform('magician_base_link', 'base_link', Time())
    assert stamped.header.frame_id == 'magician_base_link'
    assert stamped.child_frame_id == 'base_link'
    t, q = stamped.transform.translation, stamped.transform.rotation
    assert (t.x, t.y, t.z) == pytest.approx(translation)
    # q and -q represent the same orientation.
    actual = (q.x, q.y, q.z, q.w)
    sign = 1 if sum(a * b for a, b in zip(actual, quaternion)) >= 0 else -1
    assert tuple(sign * value for value in actual) == pytest.approx(quaternion)
    assert graph.node.count_publishers('/tf_static') == 1
    log = graph.log.read_text()
    assert 'Sending Dobot movement goal' not in log
    assert 'Fake PTP goal accepted' not in log


@pytest.mark.parametrize('launched_frames', [['publish_base_tf:=false']], indirect=True)
def test_external_owner_can_supply_the_transform_without_a_duplicate(launched_frames):
    """Disable our TF publisher and accept one externally owned transform."""
    graph = launched_frames
    assert graph.node.count_publishers('/tf_static') == 0
    external = StaticTransformBroadcaster(graph.node)
    stamped = TransformStamped()
    stamped.header.frame_id = 'magician_base_link'
    stamped.child_frame_id = 'base_link'
    stamped.header.stamp = graph.node.get_clock().now().to_msg()
    stamped.transform.translation.z = 0.075
    stamped.transform.rotation.w = 1.0
    external.sendTransform(stamped)
    graph.wait(lambda: graph.buffer.can_transform('magician_base_link', 'base_link', Time()))
    result = graph.buffer.lookup_transform('magician_base_link', 'base_link', Time())
    assert result.transform.translation.z == pytest.approx(0.075)
    assert graph.node.count_publishers('/tf_static') == 1


def test_non_finite_offset_stops_launch_before_nodes_start():
    """Reject an invalid launch argument rather than publishing an invalid frame."""
    domain = 100 + uuid.uuid4().int % 70
    result = subprocess.run(
        ['ros2', 'launch', 'depalletizing_pick_place', 'depalletizing.launch.py',
         'simulation:=true', 'use_rviz:=false', 'base_offset_z_mm:=nan'],
        env=dict(os.environ, ROS_DOMAIN_ID=str(domain)),
        capture_output=True, text=True, timeout=20,
    )
    log = result.stdout + result.stderr
    assert result.returncode != 0, log
    assert 'base_offset_z_mm must be a finite number' in log
    assert 'process started with pid' not in log
