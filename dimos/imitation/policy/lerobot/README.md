# LeRobot Policy Module

`LeRobotPolicyModule` runs trained LeRobot policies in a managed Python-native
subprocess. Its LeRobot, Transformers, Torch, and NumPy versions live in the
`native/python/lerobot` project and do not change the main DimOS environment.

The host contract subscribes to:

- `color_image: Image`
- `coordinator_joint_state: JointState`
- `button_pressed: Buttons`
- `teleop_buttons: Buttons`

It submits complete, timestamped action chunks to the existing
`joint_trajectory` task through the control coordinator. The state and action
vectors use `joint_names` order, including any gripper joint. The policy output
is already postprocessed into each joint's native absolute coordinate; the
runtime does not reinterpret gripper values.

```python
from dimos.imitation.policy.lerobot.module import LeRobotPolicyModule

policy = LeRobotPolicyModule.blueprint(
    policy_path="outputs/pick/checkpoints/last/pretrained_model",
    task="pick up the object",
    joint_names=["arm/joint1", "arm/joint2", "arm/gripper"],
    fps=30.0,
    robot_type="my_robot",
    image_width=640,
    image_height=480,
)
```

The module exposes `preflight_rollout`, `start_rollout`, `stop_rollout`, and
`rollout_status` RPCs. Preflight loads the checkpoint and processors, validates
the control task and fresh live observations, and sends no trajectory.
`start_rollout` refuses to run until preflight passes and rechecks observations
before starting. `start_rollout(max_chunks=N)` stops by itself after N chunks
have run for their full duration, e.g. one chunk for a first test on hardware
(`demo_drive_rollout --chunks 1`). `preview_rollout` predicts one chunk from
the live observations and returns it without sending anything
(`demo_preview_rollout`).
The runtime rejects missing or stale observations, missing joints, non-finite
values, incompatible checkpoint features, and malformed action chunks. Pressing the
configured Quest button (A by default) toggles a preflighted rollout. Pressing
either middle-finger grip stops rollout. Release both grips before explicitly
restarting; releasing a grip alone never resumes the policy.

The runtime calls LeRobot's `predict_action_chunk()`, postprocesses the entire
chunk, clips every action dimension to the checkpoint's recorded data range,
and executes its first `n_action_steps` at the configured `fps`. Trajectory execution uses the coordinator's existing start-position and velocity handling. Configure `fps` to
match the action frequency used by the training dataset.

A checkpoint fine-tuned from a pretrained base, such as `lerobot/smolvla_base`
with `--rename_map`, keeps the base model's input features in its config, so
the feature check refuses it. Make a rollout copy that states the dataset's own
features; the weights, statistics and model inputs stay the same:

```bash
python -m dimos.imitation.policy.lerobot.rollout_checkpoint \
    outputs/pick/checkpoints/last/pretrained_model outputs/pick/rollout \
    --dataset /path/to/training/dataset
```

`xarm6-lerobot-rollout` runs such a policy on the xArm6 with its wrist
RealSense, at half the training speed (`--policy.fps`) under a joint speed cap.

An optional `guard` (`ChunkGuardConfig` in [guard.py](guard.py)) checks every
clipped chunk before it is sent: forward kinematics of the arm's URDF chain
gives the tool position for the current joints and for each executed action.
The rollout stops, sending nothing, when the first target is more than
`max_start_jump_m` from the tool, one step moves the tool more than
`max_step_m`, or a target leaves the `workspace_min`/`workspace_max` box in the
chain's base frame. Preflight and start refuse a tool already outside the box.
With `max_tracking_error_m`, the runtime also watches each chunk while it runs:
it stops and cancels the trajectory when the tool falls further than that off
the chunk's planned path (allowing `tracking_lag_s` of lag), or when the joint
state goes stale, e.g. the arm pressing on an object or stopped by a fault.
Each chunk that finishes logs its largest tracking error.
The xArm6 blueprint sets these from its pick demos; override them per run, e.g.
`--guard.max-start-jump-m 0.03`.

Current limitation: this contract assumes every postprocessed action is an
absolute target in the connected hardware joint's native coordinate. A generic
contract for checkpoints that encode grippers in normalized or device-specific
coordinates remains future work; this runtime does not special-case those
grippers.

Run isolated runtime checks with:

```bash
cd native/python/lerobot
uv run --isolated --locked --group tests --with-editable ../../.. python -m pytest
uv run --isolated --locked --group tests --with-editable ../../.. python -m mypy
```
