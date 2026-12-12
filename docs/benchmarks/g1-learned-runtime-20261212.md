# Learned reference runtime screen, 2026-12-12

Historical first screen. The later [operator checks](/docs/benchmarks/g1-operator-20261212.md)
supersede the default-off state and travel metric below, add physical wrist
scoring and enable the existing Local/HGPT simulation choices. This record
retains the original evidence and its limits.

Experimental HGPT and Holosoma-Local task wiring now uses the shared SONIC
locomotion planner and waist/arm wrist-reference constraints. One asynchronous
planner job runs outside the motor tick. Tasks retain their native tracker,
history, gains, command expiry and coordinator actuator ownership. Current and
preview wrist solvers have separate state. Stop requests reject pending moving
plans and request an idle reference while retaining wrist targets.

The setting `learned_reference=True` is simulation-only and remains **off by
default**, including the existing meta-blueprint. This screen does not qualify
general operator use. SONIC and Global's existing runtime paths are unchanged.

## Measured bounded check

Each policy ran 240 frames at 50 Hz through the real G1MotorCoordinator,
released planner/tracker and existing apartment/Dex physics. HGPT used its 5010
plant; Local used Model15. Only scheduler startup was replaced with manual,
wall-clock-paced ticks. Serialized synthetic WebXR input exercised Activate,
L3 calibration, 4 cm left-hand upward movement, forward stick, release, a
320 ms input gap, L3 recovery, Hold and estop. These are **not browser or physical
AVP acceptance checks**. Camera geometry/masses are included, rendering is not.

| Policy | Frames / failures | Travel | Minimum pelvis height | Tick p95 / p99 | Input-loss pause / recovery |
| --- | --- | --- | --- | --- | --- |
| Holosoma-Local | 240 / 0 | 0.137 m | 0.747 m | 6.31 / 6.97 ms | Frames 149–157 / 158 |
| HGPT transformer | 240 / 0 | 0.211 m | 0.764 m | 4.28 / 4.90 ms | Frames 149–157 / 158 |

Both remained in three-point mode during drive and stopped motor publication
after the coordinator estop. Gates declared before execution: pelvis above
0.45 m, joint speed below 35 rad/s, tick p99 below 20 ms, travel above 0.1 m,
successful activation, input-gap pause/recovery and estop. Both passed these
limited gates. Small sample sizes do not qualify sustained timing or reliability.
Reported wrist solver residuals are kinematic reference errors, **not measured
physical tracking accuracy**. Previous matched dense-reference HGPT accuracy
failures remain unresolved by this routing/timing result.

The adjacent JSON preserves metrics, actual task status and local mem2/manifest
paths. Source harness: `outputs/shared-motion-reference-20261212/demo_live_reference.py`;
it uses the existing EvalRunner, TrackingEnvironment and mem2. That untracked
harness still needs conversion into an installed operator-evaluation suite;
these local artifact paths are not portable packaging.

## Regression coverage and remaining work

142 focused scheduler/coordinator tests pass; source mypy and Ruff pass. New
regressions cover one pending planner job, stop/calibration epochs, timeouts,
generation-time alignment, moving-horizon exhaustion, independent lookahead
state, native gain/history preservation, input-loss wrist hold and estop.

Pending: measured wrist tracking throughout live references, turns, carrying,
full workers/transports/cameras, browser and AVP input, lease/gripper/recording
workflows, portable evaluation packaging and broader policy transitions. The
existing live Holosoma-Global session was not restarted or actuated by these
tests. The full tracker-comparison goal remains unfinished.
