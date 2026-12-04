# Run a compatible checkpoint

Start with a local pretrained-model directory and the single-arm, single-camera
OpenYAM setup expected by the policy.

Stop the collection stack before launching rollout. Replace `CHECKPOINT_DIR`
with a compatible pretrained-model directory, such as
`outputs/openyam-act/checkpoints/last/pretrained_model`.

```bash skip
dimos run openyam-lerobot-rollout --daemon \
  --can-port follower_l \
  --policy.policy-path CHECKPOINT_DIR \
  --policy.task "pick up the red block" \
  --policy.device cuda \
  --wristcamera.hardware.camera-index 0
dimos imitation control
```

Use `openyam-lerobot-quest-rollout` for the graph with Quest takeover.
The shared control panel discovers `RolloutControlSpec` and shows policy
state and errors. Select **Start policy** to request execution. Before
starting, preflight loads the checkpoint and checks the control task and fresh
observations without sending a trajectory. A failed check leaves the policy
stopped and reports the error.

Q only detaches, even while the policy is active. Run `dimos imitation control`
again to reattach. Select **Stop policy** to stop execution while keeping the stack running.
To finish, select **Stop stack…**, support the arm, and confirm shutdown.
The panel is not a deadman switch: lost connectivity does not guarantee stopping
motion. Use `dimos stop` if the panel is unavailable.

## Dual OpenYAM, three cameras

For a compatible dual-arm checkpoint, use `dual-openyam-lerobot-rollout`.
The checkpoint must take left wrist, right wrist, and overhead RGB images
(640×480 at 30 Hz) plus 14 joint positions, and output 14 absolute joint
targets. The state and action order is left joints 1–6, right joints 1–6, left
jaw, right jaw. The jaw targets use the connection's native opening units.

```bash skip
dimos run dual-openyam-lerobot-rollout --daemon \
  --left-can-port follower_l --right-can-port follower_r \
  --policy.policy-path CHECKPOINT_DIR \
  --policy.task "fold towel" \
  --policy.device cpu \
  --left-wrist.hardware.camera-index /dev/video16 \
  --right-wrist.hardware.camera-index /dev/video10 \
  --overhead.hardware.camera-index /dev/video4
dimos imitation control
```

The device paths above are Anvil's defaults by index; confirm each camera's
role before launching. Use `dual-openyam-lerobot-quest-rollout` to add Quest
control. Press left-hand **X** to start (the first start runs preflight
automatically) or stop; no control panel is required. Left-hand **Y** requests
Home and stops an active rollout or cancels a pending start. Right-hand **B**
(start/save episode) and **A** (discard episode) are reserved for collection
and do not control rollout. Override the toggle binding with
`--policy.rollout-button`; it must not match a configured stop button.
Failed preflight leaves the policy stopped; the control panel shows the error.
Either grip stops rollout and gives that hand direct-pose RL control of its
arm. Releasing the grips does not restart the policy; press **X** again.

For ACT, add `--policy.temporal-ensemble-coeff 0.01` to either dual-arm rollout
command to enable LeRobot's native temporal ensembling without editing the
checkpoint. A coefficient saved in the checkpoint is used when the flag is
omitted. Ensembling predicts from the latest observations and submits one timed
action per inference. At the default 30 Hz, each loop has about 33 ms for
inference and submission; slower devices run below 30 Hz without attempting to
catch up. With no coefficient in either place, rollout still executes chunks.

See the [LeRobot module contract](/dimos/imitation/policy/lerobot/README.md)
for checkpoint and control requirements. An offline model smoke test does not
validate the cameras, CAN connections, or the physical trajectory.
