"""Publish ideal detections from a static YAML or live scene snapshots."""

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from depalletizing_msgs.msg import DetectedPart, DetectedPartArray
import rclpy
from rclpy.node import Node

from depalletizing_pick_place.camera.camera_detection import DetectionSource
from depalletizing_pick_place.camera.camera_geometry import finite_number
from depalletizing_pick_place.camera.camera_scene import load_camera_scene


class SimulatedCamera(Node):
    """Filter scene top-face centres through the configured camera FOV."""

    def __init__(self, *, parameter_overrides=None):
        """Configure a source; publishing never starts robot operations."""
        super().__init__('simulated_camera', parameter_overrides=parameter_overrides)
        share = Path(get_package_share_directory('depalletizing_pick_place'))
        default = share / 'config/scene.yaml'
        self.declare_parameter('scene_file', str(default))
        self.declare_parameter('scene_source', 'yaml')
        self.declare_parameter('publish_rate', 5.0)
        self.declare_parameter('scene_timeout', 2.0)
        scene = load_camera_scene(self.get_parameter('scene_file').value)
        self._mode = self.get_parameter('scene_source').value
        if self._mode not in ('yaml', 'topic'):
            raise ValueError('scene_source must be yaml or topic')
        rate = finite_number(self.get_parameter('publish_rate').value, 'publish_rate')
        if rate <= 0 or not math.isfinite(1.0 / rate):
            raise ValueError('publish_rate must be positive with a finite period')
        self._source = DetectionSource(scene.camera, self.get_parameter('scene_timeout').value)
        self._initial_parts = scene.parts
        self._publisher = self.create_publisher(DetectedPartArray, '/detected_parts', 10)
        if self._mode == 'topic':
            self._subscription = self.create_subscription(
                DetectedPartArray, '/scene_parts', self._on_scene, 10)
        self._waiting = False
        self._timer = self.create_timer(1.0 / rate, self._publish)
        self.get_logger().info(
            f'Simulated camera source={self._mode}; no image processing or occlusion. '
            'YAML mode is a static preview; topic mode follows live available objects.')

    def _now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _on_scene(self, message):
        try:
            if message.header.frame_id != 'base_link':
                raise ValueError('scene_parts must use base_link')
            stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
            self._source.update(message.parts, stamp, self._now())
        except ValueError as error:
            self._source.invalidate()
            self.get_logger().warning(f'Invalid scene; detections paused: {error}')

    def _publish(self):
        now = self.get_clock().now()
        seconds = now.nanoseconds / 1e9
        if self._mode == 'yaml':
            # A static oracle observes the unchanged scene anew on each tick.
            self._source.update(self._initial_parts, seconds, seconds)
        try:
            visible = self._source.visible(seconds)
        except LookupError as error:
            if not self._waiting:
                self.get_logger().warning(str(error))
                self._waiting = True
            return
        self._waiting = False
        message = DetectedPartArray()
        message.header.frame_id = 'base_link'
        message.header.stamp = now.to_msg()
        message.parts = [DetectedPart(**vars(part)) for part in visible]
        self._publisher.publish(message)


def main(args=None):
    """Run the simulated detector without starting a workflow or hardware."""
    rclpy.init(args=args)
    node = None
    try:
        node = SimulatedCamera()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
