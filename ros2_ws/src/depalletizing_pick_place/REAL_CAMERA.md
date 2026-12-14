# Real camera (Intel RealSense + AprilTags)

Setup for the real camera on Ubuntu 22.04 with ROS 2 Humble, either in WSL or
in a virtual machine (VirtualBox, VMware). Only step 2 differs. This only
installs and starts the camera and the AprilTag detector.

The workflow does not use the real camera yet: there is no adapter from
`/detections` to `/detected_parts`, and `m4.launch.py` rejects `camera:=real`
(package 16). For the simulated camera see [CAMERA.md](CAMERA.md).

In every terminal:

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=73
```

## 1. Install

Both packages are available via apt, nothing needs to be built:

```bash
sudo apt update
sudo apt install ros-humble-realsense2-camera ros-humble-apriltag-ros ros-humble-rqt-image-view
```

## 2. Pass the camera through to Ubuntu

Use a USB 3 port and cable. Only the colour stream is used (no depth), which
keeps the USB load low; this matters most over usbip and in VMs.

### WSL

Same as for the DOBOT, in PowerShell as administrator (`winget install usbipd`
once if missing):

```powershell
usbipd list
usbipd bind --busid <BUSID>
usbipd attach --wsl --busid <BUSID>
```

Repeat `attach` after replugging the camera or restarting WSL.

### Virtual machine

Shut the VM down, then:

- **VirtualBox:** Settings → USB → enable the USB 3.0 (xHCI) controller
  (needs the VirtualBox Extension Pack). Add USB device filters with vendor
  ID `8086` (Intel) and `38e5` (newer RealSense devices), product ID empty:
  the camera can reconnect with a different product ID, which a filter for
  one product would miss.

Plug the camera in after the VM has started, so the host does not claim it.
If ROS nodes on the VM must talk to other machines (for example the DOBOT
laptop), use a bridged network adapter; NAT hides the VM from the network.

### Check

On Ubuntu, `lsusb` must list a RealSense device (vendor `8086` or `38e5`).
If the camera is listed but the driver reports no device or a permission
error, the RealSense udev rules are missing: copy
`config/99-realsense-libusb.rules` from the librealsense repository on GitHub
to `/etc/udev/rules.d/`, run
`sudo udevadm control --reload-rules && sudo udevadm trigger` and replug.

## 3. Start the camera

```bash
ros2 launch realsense2_camera rs_launch.py enable_depth:=false \
  rgb_camera.color_profile:=1280x720x15
```

If the stream stutters or stops (common over usbip and in VMs), use
`rgb_camera.color_profile:=640x480x15`.

Topics:

- `/camera/camera/color/image_raw`, `/camera/camera/color/camera_info`

The calibration uses a homography from tag pixels to robot x/y, so no depth
image is needed.

## 4. Start the AprilTag detector

Save as `~/tags_36h11.yaml`:

```yaml
/**:
  ros__parameters:
    image_transport: raw
    family: 36h11
    size: 0.012        # edge of the black square in metres, measured on the print
    max_hamming: 0
    detector:
      threads: 2
      decimate: 1.0    # keep full resolution for small tags (default 2.0)
      blur: 0.0
      refine: true
      sharpening: 0.25
```

```bash
ros2 run apriltag_ros apriltag_node --ros-args --params-file ~/tags_36h11.yaml \
  -r image_rect:=/camera/camera/color/image_raw \
  -r camera_info:=/camera/camera/color/camera_info
```

`size` only affects the pose, not the ID. Use the measured edge of the printed
black square, not the nominal size.

## 5. Check

```bash
ros2 run rqt_image_view rqt_image_view
ros2 topic echo /detections | grep "id:"
```

The image must show the scene, and a tag under the camera must be reported
with the ID printed below it.

Printed tags (36h11, print at 100 %): the ID block gives the size,
80–91 = 8 mm, 100–111 = 10 mm, 120–131 = 12 mm, 140–151 = 14 mm,
160–171 = 16 mm, 200–211 = 20 mm, 240–251 = 24 mm.

## 6. Record data for offline work

Short recordings (10–20 s each, raw images are large) let package 16 be
developed without the lab:

```bash
ros2 bag record -o ~/bags/tags_$(date +%H%M) \
  /camera/camera/color/image_raw /camera/camera/color/camera_info \
  /detections
```
