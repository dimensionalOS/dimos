# Humanoid-GPT on the G1

Humanoid-GPT is a policy choice in the existing G1 whole-body meta blueprint. It uses the same sim2/hardware modules, WebXR input, Dex1 hands, cameras, mapping, Spatial Desktop controls and episode recorder as SONIC. The physical robot has not yet been validated with this policy.

## Install and run simulation

```sh
uv sync --frozen --no-default-groups --extra cpu --extra planning --extra sim --extra scene --extra unitree-dds --extra web
dimos-humanoid-gpt-models
dimos --simulation mujoco --transport zenoh run unitree-g1-sonic-wbc --choice backend=mujoco --choice policy=humanoid_gpt
```

The existing blueprint name is retained for compatibility; `policy=sonic` remains the default. Model installation is explicit, uses a pinned upstream revision and checks SHA-256 before installation. It includes the released Transformer and MLP trackers, walking policy and sample walking clip. Startup performs no downloads. `dimos-humanoid-gpt-models --check` verifies the installed assets.

Both policy choices include the head and two wrist cameras in simulation, with separate optical frames and recording streams (`color_image`, `main/left_wrist_image`, `main/right_wrist_image`). Each requests 640×480 at 10 Hz with one renderer; busy renderers drop frames instead of accumulating work. The wrist cameras use nominal 20 g, 25×25×20 mm housings mounted above the grippers, looking along wrist +x. These are simulation assumptions, not measured physical camera calibration. The real USB camera configuration is unchanged; its extrinsics still require measurement.

## Operator controls

| Control | Action |
| --- | --- |
| Left stick click (L3) | Calibrate and enter three-point tracking; click again to hold |
| Desktop W/pad or controller sticks | Select walking on nonzero input; release or input expiry stops velocity |
| Right stick click (R3) | Explicitly enter/exit walking |
| A+X | Enter/exit full-body tracking, requiring hips, both wrists, both ankles and upper spine |
| Trigger or grip | Operate the corresponding Dex1 gripper |
| A | Episode recording, with A+X and the estop chord reserved |
| A+B+X+Y | Latched emergency stop |
| Desktop Control Stop | Same coordinator emergency stop; restart required |

Arming Desktop grants input permission; real hardware still requires ACTIVATE. Velocity commands received before activation or during dry run are rejected and never queued for later. A nonzero drive command takes reference ownership from pose tracking or a clip; L3 returns to three-point tracking. Idle zero messages do not switch modes.

The Control panel shows the active reference mode, paused tracking and refusal reasons, with mode buttons generated from the task metadata. Desktop's task command viewer exposes `set_mode` as finite choices and `play_motion_clip` as the available clip list. Changing mode releases clip ownership. A clip completes by holding its final reference. `stop_motion` holds balance; it is distinct from emergency stop.

Entering walking returns the prescribed waist/arm posture from its last commanded target along a minimum-jerk trajectory, with target-space bounds of 1.5 rad/s and 6 rad/s². Its upper-body gains follow the same transition; the walker's learned 12-joint leg output is unchanged. The existing status reason reports the remaining posture transition time. This is DimOS handover behavior, not an upstream policy feature or simultaneous walking and hand tracking. Robot velocity limits and feedback deadlines remain unchanged.

Missing head/controller/body data holds the last robot reference and latches tracking paused; new packets alone do not resume movement. Explicitly re-enter tracking to recalibrate. Stale robot feedback or an inference exception latches a control fault and suppresses motor publication so the hardware deadman takes over. The real backend starts unarmed and in dry run; operator activation ramps to the upstream nominal pose before policy control.

## Policy and input contracts

The inference adapter is attributed to [Humanoid-GPT revision 9f9e7b74](https://github.com/GalaxyGeneralRobotics/Humanoid-GPT/tree/9f9e7b74ecadb532abbb34b6a779d87191a9bbb6). It reproduces its 136-value tracking observations, the released Transformer's 16-frame history, action scaling, 73-value walk observations and gait clock. Both run at 50 Hz. The walking and tracking controllers use different gains, carried atomically with positions/velocities/torques through the standard coordinator and `MotorCommandArray` to the real and sim2 hardware modules.

Upstream live teleoperation consumes full robot poses retargeted with GMR from a motion-capture skeleton. It does **not** release SONIC's sparse three-point policy interface. DimOS therefore converts calibrated head/controller references into robot arm joint references with continuous Pinocchio IK, without clutch gating. Three-point mode holds the measured torso/legs; looking around does not command torso rotation. Optional body input uses calibrated multi-frame IK. This adapter is new DimOS behavior, not upstream GMR, and upstream policy benchmark results do not validate it.

Walking and pose tracking are separate upstream policies. Simultaneous joystick locomotion and upper-body tracking is not supported by this integration. A Pico browser which supplies no body skeleton cannot enable leg tracking; controllers continue to support three-point mode.

## Validation and remaining qualification

A matched apartment-physics reproduction extended the right elbow from 1.28 to −0.5 rad during tracking, then selected walking. The original instantaneous posture change reached 37.08 rad/s, exceeding the existing 35 rad/s shutdown threshold. With the bounded posture handover, peak elbow speed was 2.39 rad/s and peak speed across all joints was 6.77 rad/s in that case. Deterministic coordinator tests cover target continuity, rate, final gains, ordinary driving, release, expiry and WebXR routing. These results establish a reproduced transition defect and its correction, not the cause of every historical fall or hardware qualification.

The simulated 5010 plant already clamps summed motor torque at each joint, including 25 Nm at the elbow; raw actuator-force diagnostics are before that clamp. Its six ankle/waist roll-pitch limits are 50 Nm, matching HGPT's 5010 training constants, while the separate checked-in URDF declares 35 Nm there. This model-variant discrepancy remains a physical-robot qualification item. No simulation torque limits were changed. Fault diagnostics include the tick interval, feedback deadline/ages, current joint state and previous motor targets so feedback expiry can be investigated separately from transition overspeed.

Validation includes direct comparisons against the pinned upstream implementations (100 MLP frames, 100 Transformer frames, 200 walking frames), sim2 balance/walk checks, and a 35-second coordinator/physics sequence exercising controller movement, tracking loss/re-entry, walk/track transitions, clip playback/exit and estop. These checks cover synthetic inputs, not an operator's headset session or physical stability.

December 11 full-graph runs initially faulted at the unchanged 100 ms feedback limit, including a preserved SONIC checkout. Speculative startup-timeout and scheduling changes were reverted. After the operator reconnected Mac power, unchanged HGPT code completed a six-minute normal full-graph run without a feedback fault and with approximately 2 ms inference. An earlier instrumented run also passed synthetic controller movement. This timing correlation supports a host power/performance explanation, but is not a controlled proof of the throttling mechanism. A subsequent recording check failed because the blueprint inherited B while its help said A; the diagnostic cleanup sent an estop and caused the observed fall. That fall was not a spontaneous policy failure.

Control regressions now cover Desktop W emission and release, velocity-to-walking selection through the real coordinator, activation/dry-run gating, command expiry, WebXR L3/pose/stick routing, and the explicit A binding with chord suppression for both policy/backend choices. The model session is mocked in these deterministic routing tests. They do not establish an operator headset session or hardware qualification. A live Spatial Desktop check then armed the Control panel, held W for two seconds and released it: 33 velocity packets reached the backend, the robot moved 0.44 m, and it remained upright without a fault. Selecting Hold in that same panel returned it to hold. The physical headset has not been exercised by this check. No physical G1 deployment was performed.

That local full-graph attempt used the existing `DIMOS_NATIVE_DIR` mechanism with a Cargo build of the unchanged, pinned voxel mapper after the normal Nix build stalled. This was a temporary validation override, not qualification of normal packaged installation or Desktop restart. No native binary or sibling-checkout import is included in this integration.

Physical deployment still requires timing and TensorRT validation on the G1, then controlled hardware evaluation. Hardware startup rejects CPU inference and unavailable GPU providers. The models are installed via the same hash-checked installer; the Jetson runtime must come from the deployment's declared, versioned GPU environment. No private upstream checkout is imported by DimOS.
