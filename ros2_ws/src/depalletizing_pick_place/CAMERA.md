# Simulated camera and observation visualization (M4 Area B)

## Build and static preview

From the repository root in ROS 2 Humble with the pinned dependencies available:

```bash
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --packages-up-to depalletizing_pick_place --symlink-install
source install/setup.bash
export ROS_DOMAIN_ID=73
ros2 run depalletizing_pick_place simulated_camera
```

In separate sourced terminals in the same unused ROS domain:

```bash
ros2 topic echo /detected_parts
ros2 topic hz /detected_parts
ros2 run depalletizing_pick_place camera_visualization
rviz2 -d src/depalletizing_pick_place/config/camera.rviz
```

The default scene path is the installed config/scene.yaml. Both nodes accept
`--ros-args -p scene_file:=/absolute/path/scene.yaml`. Restart after changing
camera pose/FOV; use the same file for both nodes. The current example has
parts 3 and 4 with top z=30.9 mm. The ideal output is 5 Hz in base_link, with
stable IDs, long-side yaw and dimensions. Confidence is 1.0 for YAML previews.

The simulated camera does not use images, tags, depth processing, occlusion,
physics, or collision/reachability/fit checks. Visibility uses top-face centres.
The drawn frustum ends at display_depth_mm (400 by default) for readability;
this is not a detection range cutoff. TF/markers use metres/radians, custom
observations use mm/degrees. Marker boxes are centred half a height below the
detected top face. The view publishes boxes, IDs and heading arrows.

Neither camera node starts robot operations. Do not mix this simulated detector
with live hardware endpoints or run it beside a real detector on the same topic.
The existing main node falls back to fixed picking before the first detection;
Area E must gate camera-based starts and handle stale detections explicitly.

## Live scene updates: contract with Area A

Use topic mode for the integrated moving/removed-object demonstration:

```bash
ros2 run depalletizing_pick_place simulated_camera --ros-args -p scene_source:=topic
```

Area A publishes complete `depalletizing_msgs/msg/DetectedPartArray` snapshots
on `/scene_parts` (proposed integration topic). Include available scene objects
before camera visibility filtering, in base_link, with top-face z, valid sizes,
unique stable IDs and an observation timestamp. Set confidence explicitly.
Publish regularly, e.g. 5 Hz, sharing the detector's ROS clock/use_sim_time.
The scene owner removes a part when it is held/no longer available; gripper
closing alone is not evidence that a specific part was picked successfully.

The detector replaces its whole scene on each update and applies FOV filtering.
An observed empty snapshot produces `parts=[]`. Missing, malformed, future or
stale source snapshots pause output instead of publishing a fake empty view.
`scene_timeout` defaults to 2 seconds. Clock rollback requires a fresh snapshot.
No YAML objects are reinserted in topic mode. YAML mode intentionally remains a
static preview and does not model object removal; it is not the multi-part scene.

For update testing without Area A's runtime node, use test_camera_ros.py: it
publishes full scene messages, removes one object, then publishes an observed
empty scene and checks marker deletion. No scene publisher or automatic removal
logic is added here; that remains Area A's responsibility.

## Visualization and TF ownership: contract with Area F

The visualization node owns base_link -> camera_link by default and broadcasts
the configured fixed transform. If Area F or the real camera already owns that
frame, run `camera_visualization --ros-args -p publish_camera_tf:=false` and supply
exactly the same transform externally. Do not publish competing parents.
`camera_frame` can change the child name (default camera_link).
No FOV_marker_origin or mesh-specific transform is needed for the line drawing.

Outputs: `/camera_markers` in camera_link and `/detected_part_markers` in base_link.
Namespaces are camera_body, camera_fov, camera_detection_boxes/labels/headings,
separate from Area A's ground-truth markers. Empty views delete disappeared IDs;
detection markers expire after marker_timeout seconds (default 2) if input stops.
Invalid frame/timestamp/data clears the previous observation markers.
The node does not label parts unreachable/non-fitting; those judgments belong
to the corresponding workflow checks and must not be inferred from visibility.

Area F integrates these two executables and the matching scene_file into launch;
this change intentionally leaves the shared launch/main node untouched.

## Tests

```bash
python3 -m pytest src/depalletizing_pick_place/test/test_simulated_camera.py src/depalletizing_pick_place/test/test_camera_visualization.py src/depalletizing_pick_place/test/test_camera_packaging.py -v
python3 -m pytest src/depalletizing_pick_place/test/test_detection_messages.py src/depalletizing_pick_place/test/test_camera_ros.py src/depalletizing_pick_place/test/test_camera_workflow_ros.py -v -rs
```

The first command tests pure scene updates, stale/invalid input, visibility,
marker deletion, unit conversions, frustum geometry and executable registration.
The second runs 14 tests using generated messages, installed entry points,
real publishers/subscribers, the existing main node, real action/service clients,
and the packaged fake PTP/gripper servers. It checks serialization, live scene
updates/removal, empty views, stale/future/malformed snapshots, recovery,
installed config files, camera-derived XYZ/yaw for two picks, slot-aligned
placement and cancellation before gripping. Control endpoints and camera topics
are remapped to unique test names. Use an unused ROS_DOMAIN_ID as above.

Run this command only after building and sourcing the Humble workspace;
acceptance requires all 14 tests to pass with no skips. Missing generated
messages/rclpy cause module skips on a non-ROS host, not an integration pass.
The tests do not establish collision safety or physical grasp/orientation
accuracy. RViz GUI appearance must still be checked visually.

The full workflow test receives repeated snapshots from an explicit test scene
publisher. It demonstrates two camera-derived pick/place cycles, then explicitly
empties the scene. The separate update test removes objects during publication.
Neither test proves physical object removal or the future Area A scene owner.

Before a demo, rebuild after applying packaging changes, then confirm:

```bash
ros2 pkg executables depalletizing_pick_place
```

Both `simulated_camera` and `camera_visualization` must appear once. Area F still
owns combined launch integration, and Area E still owns start/freshness guards.
