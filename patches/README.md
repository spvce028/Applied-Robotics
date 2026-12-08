# Patches for the DOBOT driver

`magician_ros2.patch` contains our fixes for the DOBOT driver
[jkaniuka/magician_ros2](https://github.com/jkaniuka/magician_ros2) at the commit
pinned in `dependencies.repos` (`6d322f4`).

> **Note on AI use:** These bug fixes were developed with the help of AI
> (Claude, Anthropic): analysis of the M3 hardware test log, the driver code,
> the fixes and the hardware-free tests. The team reviews and tests them on the
> real robot.

## What the patch fixes

| File | Change | Observed problem |
|---|---|---|
| `dobot_driver/dobot_driver/interface.py` | Every serial exchange takes an exclusive `flock` on the port in addition to the thread lock. Replies are read with a deadline (`DOBOT_REPLY_TIMEOUT`, default 1 s), matched by command id, and stale input is flushed before each command. `send_only` consumes the arm's reply while holding the lock. Read requests are retried once; write requests are never sent twice. | Gripper commands ignored or timing out, `/dobot_pose_raw` stopping. The gripper, motion, homing and state-publisher nodes are separate processes on the same port; the original per-process lock let them read each other's replies or block forever. |
| `dobot_state_updater/dobot_state_updater/dobot_state_publ.py` | `ignore_msg` no longer flushes the serial input buffer. | Flushing without the port lock could drop another process' reply. |
| `dobot_state_updater/dobot_state_updater/dobot_state_publ.py` | Pose and alarm polling use a monotonic clock (`STEADY_TIME`). ROS message timestamps still use the node clock. | On 8 December, WSL system-clock jumps coincided with gaps of about 20.6 s in pose, joint, and alarm messages. A passive probe's monotonic timer kept running during the gaps. |
| `dobot_kinematics/dobot_kinematics/collision_detection_server.py` | The step search loop in `linear_trajecory_to_discrete_waypoints` is replaced by its closed form. Results for normal segments are unchanged. | Validator hung on a pure rotation at the alignment waypoint. The loop never ended for segments of at most 0.5 mm, nor for lengths that are an exact multiple of 0.5 mm. |

The serial changes were tested against a simulated arm on a pseudo terminal
with two processes, 400 reads interleaved with gripper commands, a silent arm,
and stale input. Separate checks exercised the waypoint function. Before the
patch, the same checks failed or hung.

On the real Dobot, a 35-second recording after the timer update showed a maximum
pose gap of 66 ms despite another WSL clock jump of about 20 s. The next M3 dry
run completed in 40.3 s, compared with about 127 and 132 s in two runs before
the update at the same speed. Intermittent gripper reply timeouts remain open.

## Applying the patch

### Docker

Nothing to do. The `Dockerfile` imports the driver and applies the patch.

### Local workspace

If you already applied the original driver patch from project commit `74349f1`,
run this from the project root to replace it. The first two checks run before
either patch is applied:

```bash
driver=ros2_ws/src/magician_ros2
(
  set -o pipefail
  git show HEAD:patches/magician_ros2.patch | git -C "$driver" apply --cached --check - &&
  git show 74349f1:patches/magician_ros2.patch | git -C "$driver" apply --reverse --check - &&
  git show 74349f1:patches/magician_ros2.patch | git -C "$driver" apply --reverse - &&
  git show HEAD:patches/magician_ros2.patch | git -C "$driver" apply -
)
```

Rebuild the three packages in step 3 below, then restart the driver.

Assuming the driver is cloned in `~/magician_ros2_control_system_ws/src` (adjust the path):

1. Check the driver is at the pinned commit and has no local changes:
   ```bash
   git -C ~/magician_ros2_control_system_ws/src log -1 --format=%h
   git -C ~/magician_ros2_control_system_ws/src status --short
   ```
   Expected: `6d322f4` and no output. If an older local fix exists (e.g. the
   validator change from the lab machine), discard it first:
   `git -C ~/magician_ros2_control_system_ws/src checkout -- .`
2. Check and apply the patch:
   ```bash
   git -C ~/magician_ros2_control_system_ws/src apply --check ~/projects/Applied-Robotics/patches/magician_ros2.patch
   git -C ~/magician_ros2_control_system_ws/src apply ~/projects/Applied-Robotics/patches/magician_ros2.patch
   ```
3. Rebuild the changed packages (the install space contains copies, not links):
   ```bash
   cd ~/magician_ros2_control_system_ws
   source /opt/ros/humble/setup.bash
   colcon build --packages-select dobot_driver dobot_kinematics dobot_state_updater
   ```
4. Open new terminals and source as usual. Check that the patched driver is used:
   ```bash
   grep -c flock ~/magician_ros2_control_system_ws/install/dobot_driver/local/lib/python3.10/dist-packages/dobot_driver/interface.py
   ```
   A number greater than 0 means the patch is active.

To undo: `git -C ~/magician_ros2_control_system_ws/src checkout -- .` and rebuild the three packages.

### Updating the patch

Change the driver in the local clone, then regenerate the patch and keep the note at the top:
```bash
git -C ~/magician_ros2_control_system_ws/src diff
```

## If the hardware still does not work

Work through these in order and record which step changed the behaviour.

| Symptom | Check | Next step |
|---|---|---|
| Any problem | Is the patch active (step 4 above)? Is only **one** bringup running and no extra driver tool (e.g. control panel) open? `ros2 node list` | Stop duplicate nodes; every additional driver process competes for the port |
| Gripper timeout, but the jaws moved and `opened`/`closed` was published | The reply got lost between gripper server and our client (DDS), not on the serial port | 1. Try CycloneDDS: `sudo apt install ros-humble-rmw-cyclonedds-cpp`, then `export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` in **every** terminal and `ros2 daemon stop`. 2. In `gripper_client.py`, also subscribe to `gripper_status_rviz` and accept a matching status after the command as success (never open automatically on errors). 3. Temporarily raise `gripper_timeout` to see whether replies are only late |
| Gripper service reports success, jaws do not move | Serial commands are not reaching the arm | Check the patch is active; check alarms (`ros2 topic echo /dobot_alarms` or the diagnostics); power-cycle the arm and reattach USB |
| `/dobot_pose_raw` still stops | `ros2 topic hz /dobot_pose_raw` while the workflow runs | If it drops whenever other commands run, raise `DOBOT_REPLY_TIMEOUT` (e.g. `export DOBOT_REPLY_TIMEOUT=2.0` before the bringup) or lower the state publisher rate (`timer_period` in `dobot_state_publ.py`, 0.05 s → 0.1 s) |
| Commands slow after the patch | Each command without a reply now waits `DOBOT_DRAIN_TIMEOUT` (0.3 s) | Lower it, e.g. `export DOBOT_DRAIN_TIMEOUT=0.1`, if the arm answers fast enough |
| Validator still hangs on the rotation | Patch active? `dobot_kinematics` rebuilt? | Workaround without driver change: move a few millimetres in XYZ while rotating at the alignment waypoint |
| Driver cannot open the port / wrong `ttyUSB` | `ls /dev/ttyUSB*`, in Windows `usbipd list` | Reattach the USB adapter in WSL until it is `/dev/ttyUSB0` (the driver expects this path). Longer-term: make the port configurable in `dobot_driver/dobot_handle.py` (e.g. env variable `DOBOT_PORT`) and use `/dev/serial/by-id/...` |
| Still unclear | Timestamps of request/reply in the gripper client and server logs | Compare with a run against the simulation (`simulation:=true`); if the simulation works and the robot does not, the cause is driver, USB or arm, not our workflow |
