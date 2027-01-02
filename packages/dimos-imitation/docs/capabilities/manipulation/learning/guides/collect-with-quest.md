# Collect demonstrations with Quest

First [check local WebXR in simulation](/packages/dimos-arms/docs/capabilities/manipulation/openyam_integration.md#control-a-simulated-openyam-from-the-quest-browser).
Keep the arms disconnected during that check. For both setups, follow the
walkthrough's trusted LAN, certificate verification and safety instructions.
Always use `--simulation` for this check.

- For one arm, use the walkthrough's command. It uses only the right controller.
- For two arms, run `dimos --simulation run teleop-webxr-dual-openyam` instead.
  Check that the left and right controllers each engage only their own arm
  and operate the matching gripper.

Use Viser to check arm motion. It follows only the arm joints, so check the
grippers in the joint state:

1. On the host, open a second terminal in the directory where you started the
   simulation. Use the same environment, including `DIMOS_DOMAIN_ID` if set.
   Run `dimos topic echo coordinator_joint_state`. This only reads the state.
2. In `name`, find `arm/joint7` for one arm (metres, higher when closed), or
   `arm/left_gripper` and `arm/right_gripper` for two (0 closed, 1 open). Read
   each value at the same place in `position`. If the output scrolls too fast,
   press Ctrl-C in that terminal to read the last message, then rerun the
   command for new values.
3. For one arm, while holding the right middle-finger grip, squeeze and release
   the right index trigger. `arm/joint7` should rise as you squeeze and fall as
   you release.
4. For two arms, while holding only the left middle-finger grip, squeeze and
   release the left index trigger. `arm/left_gripper` should fall as you squeeze
   and rise as you release. `arm/right_gripper` should not change. Release the
   left grip and repeat with the right grip and trigger. This time only
   `arm/right_gripper` should change.

If you cannot verify every gripper, stop here and keep the arms disconnected.

Proceed only after verifying the host certificate fingerprint and the controls
in simulation.

The collection commands below use physical arms. Follow [Robot Safety](/docs/platforms/safety/index.md)
and [prepare the arms](/packages/dimos-arms/docs/capabilities/manipulation/damiao-connections.md#select-physical-can-interfaces) before starting.
Leave firmware, joint limits, speed limits and safety settings unchanged. For
hand-guided collection without Quest, use the
[OpenYAM tutorial](/packages/dimos-imitation/docs/capabilities/manipulation/learning/tutorials/openyam-hand-teaching.md).

## Record with one arm

> [!CAUTION]
> Startup can move the gripper. Clear the workspace and jaws. Have a second
> person at the physical E-stop. **B** can request the zero joint pose even
> with the grip released. Releasing the grip is not an emergency stop.

Choose new recording and dataset paths. Configure your CAN interface and wrist
camera, then launch the collection stack:

```bash skip
dimos run openyam-quest-collection --daemon \
  --can-port follower_l \
  --recorder.recording recordings/quest-001 \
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

Wrist video alone lacks the actions needed for a demonstration. The profile pairs
video and measured joint state (`coordinator_joint_state`) with attempted joint
targets (`coordinator_joint_command`). A command does not prove the controller
accepted it or the arm reached the target.

## Record with two arms

> [!CAUTION]
> Startup can move both grippers. Clear both workspaces and jaws. Have a
> second person at the physical E-stop. **B** can request the zero joint pose
> for both arms even with both grips released. Releasing either grip is not an
> emergency stop.

For two arms with Quest, launch the dual collection blueprint and attach the
same episode controls:

```bash skip
dimos run dual-openyam-quest-collection --daemon \
  --recorder.recording recordings/fold-001 \
  --episodes.task "fold the towel" \
  --left-can-port follower_l \
  --right-can-port follower_r \
  --left-wrist.hardware.camera-index /dev/video0 \
  --right-wrist.hardware.camera-index /dev/video2
dimos imitation control
```

The dual profile uses 640x480 RGB images at 30 Hz with a 20 ms alignment
tolerance anchored on the left wrist. Joint order is left arm joints 1-6,
right arm joints 1-6, left gripper, right gripper. Images and measured state
are snapshots; attempted joint commands declare `source_kind="joint_position_updates"`.
Use the [data preparation guide](/packages/dimos-imitation/docs/capabilities/manipulation/learning/guides/prepare-and-inspect-data.md)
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

Continue with [Prepare and inspect a recording](/packages/dimos-imitation/docs/capabilities/manipulation/learning/guides/prepare-and-inspect-data.md).
