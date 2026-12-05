"""Display the configured camera and observed detections, never scene truth."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from depalletizing_msgs.msg import DetectedPartArray
from geometry_msgs.msg import Point, TransformStamped
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from depalletizing_interfaces.units import mm_to_m
from depalletizing_pick_place.camera.camera_geometry import finite_number
from depalletizing_pick_place.visualization.camera_markers import (
    DetectionMarkers, camera_markers, camera_quaternion,
)
from depalletizing_pick_place.camera.camera_scene import load_camera_scene


def to_ros_marker(spec, frame, stamp, lifetime=0.0):
    """Convert a tested marker description to the standard ROS message."""
    marker = Marker()
    marker.header.frame_id = frame
    marker.header.stamp = stamp
    marker.ns, marker.id = spec.namespace, spec.id
    marker.action = Marker.DELETE if spec.action == 'delete' else Marker.ADD
    marker.type = {'cube': Marker.CUBE, 'text': Marker.TEXT_VIEW_FACING,
                   'arrow': Marker.ARROW, 'line_list': Marker.LINE_LIST}[spec.kind]
    marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = spec.position
    q = marker.pose.orientation
    q.x, q.y, q.z, q.w = spec.orientation
    marker.scale.x, marker.scale.y, marker.scale.z = spec.scale
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = spec.color
    marker.text = spec.text
    marker.points = [Point(x=x, y=y, z=z) for x, y, z in spec.points]
    marker.lifetime = Duration(seconds=lifetime).to_msg()
    return marker


class CameraVisualization(Node):
    """Show camera TF/FOV plus observed boxes, labels and heading arrows."""

    def __init__(self, *, parameter_overrides=None):
        """Read camera geometry and subscribe to the existing detection topic."""
        super().__init__('camera_visualization', parameter_overrides=parameter_overrides)
        share = Path(get_package_share_directory('depalletizing_pick_place'))
        default = share / 'config/scene.yaml'
        self.declare_parameter('scene_file', str(default))
        self.declare_parameter('camera_frame', 'camera_link')
        self.declare_parameter('publish_camera_tf', True)
        self.declare_parameter('display_depth_mm', 400.0)
        self.declare_parameter('marker_timeout', 2.0)
        self._camera = load_camera_scene(self.get_parameter('scene_file').value).camera
        self._frame = self.get_parameter('camera_frame').value
        if not self._frame.strip() or self._frame == 'base_link':
            raise ValueError('camera_frame must name a child frame distinct from base_link')
        self._timeout = finite_number(self.get_parameter('marker_timeout').value, 'marker_timeout')
        if self._timeout <= 0:
            raise ValueError('marker_timeout must be positive')
        self._camera_specs = camera_markers(
            self._camera, self.get_parameter('display_depth_mm').value)
        self._model = DetectionMarkers()
        self._camera_pub = self.create_publisher(MarkerArray, '/camera_markers', 10)
        self._detection_pub = self.create_publisher(MarkerArray, '/detected_part_markers', 10)
        self._subscription = self.create_subscription(
            DetectedPartArray, '/detected_parts', self._on_detections, 10)
        if self.get_parameter('publish_camera_tf').value:
            self._tf = StaticTransformBroadcaster(self)
            transform = TransformStamped()
            transform.header.stamp = self.get_clock().now().to_msg()
            transform.header.frame_id = 'base_link'
            transform.child_frame_id = self._frame
            t = transform.transform.translation
            t.x, t.y, t.z = (mm_to_m(v) for v in
                             (self._camera.x, self._camera.y, self._camera.z))
            q = transform.transform.rotation
            q.x, q.y, q.z, q.w = camera_quaternion(self._camera)
            self._tf.sendTransform(transform)
        self._camera_timer = self.create_timer(1.0, self._publish_camera)
        self._publish_camera()

    def _publish_camera(self):
        stamp = self.get_clock().now().to_msg()
        message = MarkerArray()
        message.markers = [to_ros_marker(spec, self._frame, stamp)
                           for spec in self._camera_specs]
        self._camera_pub.publish(message)

    def _on_detections(self, message):
        stamp = message.header.stamp
        now = self.get_clock().now()
        age = now.nanoseconds / 1e9 - (stamp.sec + stamp.nanosec / 1e9)
        try:
            if message.header.frame_id != 'base_link' or not 0 <= age <= self._timeout:
                raise ValueError('Expected fresh detections in base_link')
            specs = self._model.update(message.parts)
        except ValueError as error:
            specs = self._model.update(())
            stamp = now.to_msg()
            self.get_logger().warning(f'Detection markers cleared: {error}')
        output = MarkerArray()
        output.markers = [to_ros_marker(spec, 'base_link', stamp, self._timeout)
                          for spec in specs]
        self._detection_pub.publish(output)


def main(args=None):
    """Run camera visualization with no robot commands."""
    rclpy.init(args=args)
    node = None
    try:
        node = CameraVisualization()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
