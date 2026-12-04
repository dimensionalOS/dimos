# Collect demonstrations with Quest

Use this guide when your OpenYAM Quest teleoperation setup already works. For
hand-guided collection without Quest, use the
[OpenYAM tutorial](/docs/capabilities/manipulation/learning/tutorials/openyam-hand-teaching.md).

## Record with one arm

Configure your CAN interface and wrist camera, then launch the collection stack.
Recordings default to `~/.dimos/recordings/recording-YYYYMMDD-HHMMSS`. Use
`--recording <path>` to choose a different, new directory.

```bash skip
dimos run openyam-quest-collection --daemon \
  --can-port follower_l \
  --episodes.task "pick up the cube" \
  --wrist.hardware.camera-index /dev/video0
dimos imitation control
```

Use your configured Quest teleoperation connection to control the arm. The panel
controls episode boundaries, not teleoperation:

| Control | Action |
| --- | --- |
| Start episode | Start a take |
| Save episode | Save the active take |
| Discard | Discard the active take |
| Q | Detach; during recording, press Q again to confirm |

The profile records measured joint state and the main coordinator's
`coordinator_joint_command` stream. These actions represent attempted commands;
they do not prove acceptance by the controller or physical arrival at a target.

## Record with two arms

For two arms with Quest, connect the left wrist, right wrist, and overhead
cameras. Launch the dual collection blueprint and attach the same episode
controls. Replace the example device paths with your cameras' color devices:

```bash skip
dimos run dual-openyam-quest-collection --daemon \
  --episodes.task "fold the towel" \
  --left-can-port follower_l \
  --right-can-port follower_r \
  --left-wrist.hardware.camera-index /dev/video0 \
  --right-wrist.hardware.camera-index /dev/video2 \
  --overhead.hardware.camera-index /dev/video4
dimos imitation control
```

In the dual collection blueprint, press **B** on the right controller to start
or save a take, or **A** to discard it. Press **Y** on the left controller with
both grips released to move both arms to their Home presets. **X** is unbound.

The dual profile records 640x480 RGB images at 30 Hz from all three cameras,
with a 50 ms alignment tolerance anchored on the left wrist. The overhead view
is saved as `observation.images.overhead`. Joint order is left arm joints 1-6,
right arm joints 1-6, left gripper, right gripper. Images and measured state are
snapshots; attempted joint commands declare `source_kind="joint_position_updates"`.
Use the [data preparation guide](/docs/capabilities/manipulation/learning/guides/prepare-and-inspect-data.md)
with the dual recording and dataset paths. Dual-arm collection does not imply support for dual-arm rollout.

The collection Blueprint constructs dual teleop with
`ViserVisualizationConfig(host="0.0.0.0")`; ordinary dual teleop retains its
local-only default. Open `http://ROBOT_HOST:8095` on a trusted network, or restrict
access with `--manipulationmodule.visualization.host 127.0.0.1`.

## Finish and prepare the recording

Save or discard the final take. Select **Stop stack…**, support the arms, and
confirm shutdown. Press **Q** to detach instead if you want the stack to keep
running. Detaching or losing the connection does not stop the robot or recorder.
Reattach with `dimos imitation control` if needed.

Continue with [Prepare and inspect a recording](/docs/capabilities/manipulation/learning/guides/prepare-and-inspect-data.md).
