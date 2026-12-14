"""Publish the static RViz scene (pallet, parts, shredder) from scene.yaml (A3).

This node displays shared scene configuration only. It is not the runtime
scene-state owner; A7 owns live attachment/removal via /scene_parts.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import MarkerArray

from depalletizing_pick_place.visualization.camera_visualization import to_ros_marker
from depalletizing_pick_place.visualization.scene_markers import load_scene_geometry, scene_markers


def default_scene_path():
    """Resolve the packaged shared scene YAML."""
    return str(Path(get_package_share_directory('depalletizing_pick_place'))
               / 'config/scene.yaml')


class SceneVisualization(Node):
    """Publish static scene markers for RViz."""

    def __init__(self, **kwargs):
        super().__init__('scene_visualization', **kwargs)
        self.declare_parameter('scene_file', default_scene_path())
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('publish_rate', 1.0)

        scene_file = self.get_parameter('scene_file').value
        self.frame_id = self.get_parameter('frame_id').value
        publish_rate = float(self.get_parameter('publish_rate').value)
        if publish_rate <= 0:
            raise ValueError('publish_rate must be positive')

        self._markers = scene_markers(load_scene_geometry(scene_file))
        self._publisher = self.create_publisher(MarkerArray, '/scene_markers', 10)
        self._timer = self.create_timer(1.0 / publish_rate, self._publish)
        self._publish()
        self.get_logger().info(f'Scene visualization loaded from {scene_file}')

    def _publish(self):
        stamp = self.get_clock().now().to_msg()
        markers = [to_ros_marker(spec, self.frame_id, stamp) for spec in self._markers]
        self._publisher.publish(MarkerArray(markers=markers))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SceneVisualization()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
