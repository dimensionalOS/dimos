# Contextual actions in Spatial Desktop

December 13, 2026. **Simulation prototype.** DimOS `pim/feat/g1-tote-learning-loop`
at `89c791e6bf` plus the `stance` JSON in this change, Spatial Desktop
`pim/feat/contextual-actions` at `80108a3`. Reproduction requires the kitchen
[scene archive](/dimos/simulation/scenes/kitchen_living/README.md),
the G1 models and the sparse GlobalMocap checkpoint. This tests live
operation with simulator truth. Keep the hardware backend out of this check.

## Run

```sh
dimos --transport zenoh --viewer none --dtop run unitree-g1-sonic-wbc \
  --choice backend=mujoco --choice policy=holosoma_global_mocap \
  --choice scene=kitchen_living --choice recording=off --choice localization=truth \
  --kitchenliving.main-spawn=tote_approach \
  '--kitchenliving.tote-scale=[0.75,0.6666666666666666,0.75]'
```

Open Spatial Desktop. The task view follows the robot. Map returns to the
existing layers. Use Control to arm the simulator. The deck shows a current
choice, availability, measured forces, progress and cancellation. Use
`[` and `]` to change choice and `X` to execute. The Routines panel lets
you click actions, build an ordered sequence and save it locally. Each
step is rechecked against current evidence. Keep Control open while armed.
Recording was explicitly off in this test. No headset was connected.

The native controller still owns the hands and body. A lift waits with
the grasp held between actions. A stopped routine is not a request to
open the hands. Release and reset requires a supported load. A dropped or
unreachable load may need a fresh simulation.

## Trace from one browser session

The operator drove backwards 31 cm with S, released it and started the
following three previously saved routines with the mouse. No reset or
direct actuator calls between them. Names are local to the account.
Coordinates below are in metres in the apartment frame.

| Routine | Steps | Final measured XY | Target error |
| --- | --- | ---: | ---: |
| Sort left | Approach, pick, place left, return to stance | (−0.4744, −0.0496) | 16 mm |
| Return to centre | Approach, pick, place centre, return to stance | (−0.4659, 0.0737) | 8 mm |
| Deliver and step back | Approach, pick, carry, place on counter, step back | (−0.919, 2.571) | 14 mm |

All three ended with 8.3 N support, no measured finger contact and verified
stance in run `20261213-033707-10cb`. Each release required a continuous
one-second interval of stable hands-free support at the observation rate.
A 500 Hz audit is still needed to exclude shorter contact interruptions.
The last motion took about one minute including withdrawal. A separate
session had a 71 mm miss at the 25 mm hover gate and **failed** before
opening. A weak one-handed grasp in an earlier build prevented lift and
was released only on measured table support.

Candidate SHA-256 `54221a36fa9a5fdb925e2f257850a27700f84b489150e0bcf9b51be18389e116`.
The operator prototype adds stance alignment and a 70 ms temporal smoothing
kernel on the body reference. The earlier evaluation baseline remains frozen.
An experiment aligning the endpoint to the nominal wrists failed the
bounded descent check in both routes on development seed 83. Reducing the
predicted descent drift left 26 and 70 mm errors. Those changes are excluded.

The task currently recognizes the small sand tote, two named table marks and
the counter from a bounded aisle. The gates do not cover another layout,
floor placement, liquid pouring or physical robot operation. Scene loading
used cached, previously prepared assets and a local build of the locked
voxel mapper via its executable setting. A clean deployment has separate
packaging requirements.
