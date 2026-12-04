# G1 SONIC, Quest controllers and Dex1

`unitree-g1-sonic-quest-sim` composes Jeff's sim2 G1 body with two Dex1 hardware
modules, a head camera, SONIC, the existing WebXR input module, and episode
recording. Spatial Desktop discovers the hardware models, TF, controls and
recording streams from the running blueprint.

## Run the simulation

Use Python 3.11 or 3.12 and the integration branch containing the sim2 G1 stack:

```bash
uv sync --extra sim --extra scene --extra manipulation
source .venv/bin/activate
dimos --transport zenoh --viewer none run unitree-g1-sonic-quest-sim --daemon
```

Select this checkout in Desktop, open Spatial Desktop, and enter VR from its
HTTPS address on the Quest. Arm the controls and enable headset arms. Hold both
grip buttons to clutch the arms; the triggers close their respective grippers.
Releasing a grip freezes the arm reference while SONIC continues balancing.
Press B to start/save a take and Y to discard, or use Spatial Desktop's episode
controls. The scene's fixed frame is `office_555`; the body base is
`main/base_link`. A `cmd_vel` input is also exposed for SONIC locomotion.

The simulated G1 starts at SONIC's standing pose with no startup interpolation.
Physical hardware retains its measured-pose ramp and explicit arming procedure.

## Ownership and data

Controller poses feed the existing bimanual `TeleopIKTask` and G1 Pink solver.
The targets are the two tool mounting planes from Unitree's description, not a
calibrated grasp center. IK supplies fourteen arm references to SONIC; SONIC
alone owns the twenty-nine body motor commands. The separate SMPL full-body
WebXR reference mode cannot be enabled simultaneously with controller IK.

Each Dex1 is a `HardwareModule` and `ConnectionModule`. The DDS and sim2
implementations share limits, rate limiting, stale-feedback checks and command
timeouts. The body variant removes the rubber hands and uses the vendor's bare
wrist inertia before mounting the grippers. The fingers have opposed axes and a
mechanical equality constraint in MuJoCo.

The recorder writes timestamped streams to
`~/.local/state/dimos/recordings/session_g1_sonic_<timestamp>.db`: camera images,
body joint measurements and policy commands, controller poses/buttons, each
gripper's commands and motor/finger measurements, and episode status events.
The status stream defines saved/discarded intervals; the session database also
contains samples outside those intervals. Training dataset conversion remains
a separate operation.

## Verification and current limits

The real MuJoCo tests cover finger travel, actuator force bounds and coupling
under asymmetric load. A synthetic tracked Quest session through Spatial
Desktop exercised arm movement and both grippers with the body upright; a
separate WebSocket trace saved an 8.7-second episode with image, command and
feedback streams. These checks do not establish physical Quest tracking or
physical whole-body teleoperation.

Under host stalls the unchanged feedback watchdog latches a fault and the
simulated body falls. Stop and restart that simulation before another take.
Sustained behavior while the host is heavily loaded remains unresolved.
The Dex1 finger coordinate is a vendor endpoint model; physical aperture,
contact forces and simulation gains have not been identified from hardware.

This integration depends on the SONIC PR stack, the sim2 G1 blueprint stack,
the Dex1 hardware module, and sim2's nested-mount/actuator fixes. It is not a
standalone replacement runtime.
