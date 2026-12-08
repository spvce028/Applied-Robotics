# Simulated camera

## Run

From the repository root in ROS 2 Humble:

```bash
source /opt/ros/humble/setup.bash
cd ros2_ws
colcon build --packages-up-to depalletizing_pick_place --symlink-install
source install/setup.bash
export ROS_DOMAIN_ID=73
ros2 launch depalletizing_pick_place m4.launch.py use_rviz:=true
```

Omit `use_rviz:=true` for headless use. This launches fake hardware and the
camera without starting motion. Use `scene_file:=/absolute/path/scene.yaml`
to override geometry. Restart after config changes.

## Interface

- `/detected_parts`: `DetectedPartArray`, normally 5 Hz. Stable IDs, top-face
  XYZ and dimensions in mm, long-side yaw in degrees `(-90,90]`, frame `base_link`.
- YAML mode repeatedly observes static objects. `scene_source:=topic` uses
  complete `/scene_parts` snapshots from Area A, published regularly with fresh
  timestamps and unique IDs. Area A owns attachment/removal.
- Empty observations publish `[]`. Missing, malformed or expired input pauses
  output; default source timeout is 2 seconds. Topic mode never falls back to YAML.
- RViz topics: `/camera_markers` and `/detected_part_markers`.
  Visualization owns `base_link -> camera_link`; use `publish_camera_tf:=false`
  when another broadcaster owns it. TF/markers use metres and radians.

Visibility checks top-face centres against the camera FOV. There is no image
processing, occlusion, physics or collision checking. Real-camera integration
comes later. The workflow still needs Area E's initial/stale detection guards.

## Check

In the sourced workspace:

```bash
ros2 topic echo /detected_parts --once
ros2 topic hz /detected_parts
python3 -m pytest src/depalletizing_pick_place/test/test_camera*.py \
  src/depalletizing_pick_place/test/test_simulated_camera.py \
  src/depalletizing_pick_place/test/test_detection_messages.py -v -rs
```

ROS tests must execute without module skips. See the [M4 guide](README.md#m4-simulation)
for workflow commands and acceptance preparation.
