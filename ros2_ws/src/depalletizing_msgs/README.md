# Detection interface

Both simulated and real perception publish `depalletizing_msgs/msg/DetectedPartArray`
on `/detected_parts` (proposed rate: 5 Hz). Each message is a complete snapshot of
currently visible parts, not an incremental update. Publish `parts=[]` for an
observed empty view; a missing message is not an empty observation.

## Fields

`header.frame_id` is `base_link`; `header.stamp` is observation time, not the time
an old observation is republished. Coordinates and dimensions are **mm**, angles
are **degrees**. Custom message units differ from standard ROS TF, markers and
joint states. Reuse `depalletizing_interfaces.units` at those boundaries.

| Field | Meaning |
|---|---|
| `id` | Nonempty unique instance ID, stable across observations. May be a tag ID or an ID assigned by a tagless tracker. |
| `x`, `y` | Centre of the object's footprint in base_link. |
| `z` | Absolute top-face height, not centre height or object height. |
| `yaw` | Long-side heading in (-90, 90]; use normalize_part_yaw. |
| `length`, `width`, `height` | Finite positive dimensions; length is at least width. |
| `confidence` | Finite value in [0, 1]; an ideal synthetic source may use 1.0. |

All pose fields must be finite. IDs must not change at every timer tick. The
consumer reserves one snapshot for execution and handles stale detections and
completed IDs. Object pose is not automatically a calibrated gripper grasp pose.
Messages and successful gripper commands do not prove physical pickup.

## Current scene example

`depalletizing_pick_place/config/scene.yaml` is plain YAML, not ROS parameters.
Part 3 has x=191.5, y=-41.6, yaw=20 and dimensions 47.8 x 15.8 x 20.9 mm.
Its top face is `pallet.z + pallet.height + part.height = 30.9` mm.
Two instances cannot share an ID. The current schema uses one instance per tag.
AprilTags are a possible camera implementation, not a message requirement.

## Camera geometry and initial scene snapshot

`depalletizing_pick_place.camera.camera_scene.load_camera_scene(path)` validates the
camera-relevant subset of the shared YAML and returns an immutable CameraScene
with CameraModel and ScenePart values. Unrelated shredder/gripper fields are not
validated here; their owners retain that responsibility. The loader does not
filter unreachable or oversized parts. Configuration errors raise ValueError;
missing/unreadable files raise the normal filesystem exception.

`camera_geometry.world_to_camera((x,y,z), camera)` keeps mm units.
`camera_geometry.is_point_visible(point, camera)` checks an ideal angular FOV.
Camera axes are +X forward, +Y left, +Z up; the base_link camera pose has
R = Rz(yaw) Ry(pitch) Rx(roll). Pitch +90 degrees therefore looks down, matching
the current scene. Horizontal FOV constrains local Y; vertical FOV local Z.
Edges are included, points on/behind the camera plane are excluded.
This is camera_link, not an optical frame (+Z forward, +X right, +Y down).

Only top-face centres are checked. There is no near/far clipping, occlusion,
image processing or physics. This static initial snapshot is not the runtime
scene state. Area A owns object attachment/removal; the future camera publisher
must consume current scene updates so removed objects do not reappear.
RViz displays scene data; it is not the source of scene truth.

## Build and tests

From the repository root in ROS 2 Humble with the pinned dependencies available:

```bash
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --packages-up-to depalletizing_pick_place --symlink-install
source install/setup.bash
ros2 interface show depalletizing_msgs/msg/DetectedPartArray
python3 -m pytest src/depalletizing_pick_place/test/test_camera_geometry.py src/depalletizing_pick_place/test/test_camera_scene.py src/depalletizing_pick_place/test/test_detection_messages.py -v -rs
```

Generated-message tests require a built ROS workspace and must execute for ROS
acceptance. Geometry/scene tests need pytest and PyYAML but no ROS.
The simulated-camera publisher, camera TF and observation markers are now
implemented in depalletizing_pick_place; see its
[M4 guide](../depalletizing_pick_place/README.md#m4-simulation) for commands and
the live scene-update contract.
The current workflow does not yet enforce all documented freshness/field rules;
Area E must enforce those at its input boundary before hardware use.
