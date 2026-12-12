# Contextual actions in Spatial Desktop

December 13, 2026. **Simulation prototype.** DimOS `pim/feat/g1-tote-learning-loop`
at `80dc74fac6`, Spatial Desktop `pim/feat/contextual-actions` at
`c72481b`. Earlier trials below identify their own inputs. Reproduction requires the kitchen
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

The first version recognized the small sand tote, two table marks and
the counter from a bounded aisle. The run used previously prepared
assets and a local build of the locked voxel mapper via its executable
setting. A clean deployment has separate packaging requirements.

## Two work areas in one room

Use a clean checkout of the matching DimOS revision and its installed
dependencies. From the repository root, seal the program that aligns
above the table before descending. Use an existing local directory for
artifacts or a fresh temporary one as shown here.

```sh
WORK=$(mktemp -d)
python -m dimos.robot.unitree.g1.tote_artifact \
  docs/benchmarks/robot-loop-20261213/table-alignment.json "$WORK/operator.zip" \
  --source-revision "$(git rev-parse HEAD)" --lockfile uv.lock
dimos --transport zenoh --viewer none --dtop run unitree-g1-sonic-wbc \
  --choice backend=mujoco --choice policy=holosoma_global_mocap \
  --choice scene=kitchen_living --choice recording=off --choice localization=truth \
  --kitchenliving.main-spawn=sage_approach \
  '--kitchenliving.tote-scale=[0.75,0.6666666666666666,0.75]' \
  --main-controlcoordinator.tote-action-bundle="$WORK/operator.zip"
```

- **Room** follows the robot. Arm in **Control**, use WASD and Q/E,
  release the keys and look for the prompt over an accessible object.
  X confirms the selected action. To work on the sand tote first use
  `tote_approach` as the spawn.
- After lifting, select a table placement with the brackets. Pick a
  position using a 3D mark, the slider, or comma and period. X commits.
  The table strip covers 15 sampled centres at each reviewed edge.
  Align with the moved tote before picking it up again. The carry route
  starts at the centre mark on the sand side only.
- **Routines → Saved → Targets** previews the same actions at the new
  object. Choose every ambiguous destination. **Run once** keeps the
  saved version intact. A saved routine always retains its original
  object unless the operator or agent binds replacement targets.
- Use Cancel on a running action to interrupt it. Check the contacts
  and available recovery before moving again. A release followed by
  withdrawal at the counter can end in *retreated*. This clears the
  robot without claiming a successful placement. **E-stop** is separate.
  See [recording and calibration evidence](/docs/benchmarks/robot-loop-20261213/recording.md).

Run `20261213-055719-0035` used DimOS `f1fa6277d3` and bundle
`b55639d1a32b5ce5bbf7eabbafff5eb85e196e582249e430276deea1fcd29e92`.
The first browser placement moved the sage tote left with 5.5 mm
final error. Applying the sand routine's steps to explicit sage
targets returned it to 9.7 mm from the centre mark. The operator then
walked around the same table, aligned, picked up the sand tote,
carried it to the counter and withdrew. Final error was 22.8 mm with
8.3 N support. One sample during placement reached 26.4 N. Stable
final support alone cannot establish a smooth landing.

This scope excludes obstructed destinations, arbitrary floor placement,
liquid pouring and physical operation. The office video workflow uses a
[separately reviewed table](/docs/benchmarks/robot-loop-20261213/README.md)
with a single object and no counter route.
