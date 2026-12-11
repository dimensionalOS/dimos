# Humanoid-GPT on the G1

Humanoid-GPT is a policy choice in the existing G1 whole-body meta blueprint. It uses the same sim2/hardware modules, WebXR input, Dex1 hands, cameras, mapping, Spatial Desktop controls and episode recorder as SONIC. The physical robot has not yet been validated with this policy.

## Install and run simulation

```sh
uv sync --frozen --no-default-groups --extra cpu --extra planning --extra sim --extra scene --extra unitree-dds --extra web
dimos-humanoid-gpt-models
dimos --simulation mujoco --transport zenoh run unitree-g1-sonic-wbc --choice backend=mujoco --choice policy=humanoid_gpt
```

The existing blueprint name is retained for compatibility; `policy=sonic` remains the default. Model installation is explicit, uses a pinned upstream revision and checks SHA-256 before installation. It includes the released Transformer and MLP trackers, walking policy and sample walking clip. Startup performs no downloads. `dimos-humanoid-gpt-models --check` verifies the installed assets.

## Operator controls

| Control | Action |
| --- | --- |
| Left stick click (L3) | Calibrate and enter three-point tracking; click again to hold |
| Right stick click (R3) | Enter/exit walking; sticks command translation and turning in this mode |
| A+X | Enter/exit full-body tracking, requiring hips, both wrists, both ankles and upper spine |
| Trigger or grip | Operate the corresponding Dex1 gripper |
| A | Episode recording, with A+X and the estop chord reserved |
| A+B+X+Y | Latched emergency stop |
| Desktop Control Stop | Same coordinator emergency stop; restart required |

Desktop's task command viewer exposes `set_mode` as finite choices and `play_motion_clip` as the available clip list. Changing mode releases clip ownership. A clip completes by holding its final reference. `stop_motion` holds balance; it is distinct from emergency stop.

Missing head/controller/body data holds the last robot reference and latches tracking paused; new packets alone do not resume movement. Explicitly re-enter tracking to recalibrate. Stale robot feedback or an inference exception latches a control fault and suppresses motor publication so the hardware deadman takes over. The real backend starts unarmed and in dry run; operator activation ramps to the upstream nominal pose before policy control.

## Policy and input contracts

The inference adapter is attributed to [Humanoid-GPT revision 9f9e7b74](https://github.com/GalaxyGeneralRobotics/Humanoid-GPT/tree/9f9e7b74ecadb532abbb34b6a779d87191a9bbb6). It reproduces its 136-value tracking observations, the released Transformer's 16-frame history, action scaling, 73-value walk observations and gait clock. Both run at 50 Hz. The walking and tracking controllers use different gains, carried atomically with positions/velocities/torques through the standard coordinator and `MotorCommandArray` to the real and sim2 hardware modules.

Upstream live teleoperation consumes full robot poses retargeted with GMR from a motion-capture skeleton. It does **not** release SONIC's sparse three-point policy interface. DimOS therefore converts calibrated head/controller references into robot arm joint references with continuous Pinocchio IK, without clutch gating. Three-point mode holds the measured torso/legs; looking around does not command torso rotation. Optional body input uses calibrated multi-frame IK. This adapter is new DimOS behavior, not upstream GMR, and upstream policy benchmark results do not validate it.

Walking and pose tracking are separate upstream policies. Simultaneous joystick locomotion and upper-body tracking is not supported by this integration. A Pico browser which supplies no body skeleton cannot enable leg tracking; controllers continue to support three-point mode.

## Validation and remaining qualification

Validation includes direct comparisons against the pinned upstream implementations (100 MLP frames, 100 Transformer frames, 200 walking frames), sim2 balance/walk checks, and a 35-second coordinator/physics sequence exercising controller movement, tracking loss/re-entry, walk/track transitions, clip playback/exit and estop. These checks cover synthetic inputs, not an operator's headset session or physical stability.

The full Office555/Desktop graph has **not passed sustained control validation**. December 11 macOS runs latched feedback faults against the unchanged 100 ms limit. A later audit exercised the actual mounted G1/Dex1 model, SimBody IMU conversion, coordinator arbitration, atomic motor messages and world actions for 30 virtual seconds with that same 100 ms limit: minimum body height was 0.767 m and maximum tilt was 2.39 degrees. This verifies the command and observation contract under timely delivery; it does not qualify realtime delivery between workers. The earlier 35-second synthetic mode sequence used a one-second allowance and likewise does not establish realtime performance.

With the experimental runtime changes removed, the live full graph balanced for about 13 seconds before a 109 ms feedback gap, with the last inference taking 6.8 ms. An instrumented run subsequently recorded delays at both the world-to-body and body-to-controller delivery boundaries before another fault. The preserved SONIC checkout also reproduced a feedback timeout; this rules out attributing the timeout solely to HGPT inference, but does not explain the difference from earlier successful SONIC sessions. The startup-timeout and macOS scheduling changes were reverted because they did not establish a fix. No physical G1 deployment was performed. HGPT task status now reports feedback ages and inference wall/CPU time at a fault for further diagnosis.

That local full-graph attempt used the existing `DIMOS_NATIVE_DIR` mechanism with a Cargo build of the unchanged, pinned voxel mapper after the normal Nix build stalled. This was a temporary validation override, not qualification of normal packaged installation or Desktop restart. No native binary or sibling-checkout import is included in this integration.

Physical deployment still requires timing and TensorRT validation on the G1, then controlled hardware evaluation. Hardware startup rejects CPU inference and unavailable GPU providers. The models are installed via the same hash-checked installer; the Jetson runtime must come from the deployment's declared, versioned GPU environment. No private upstream checkout is imported by DimOS.
