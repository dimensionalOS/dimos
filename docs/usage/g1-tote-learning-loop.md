# G1 tote learning-loop experiment, 12 December 2026

## Current result after the one-hour counter-transfer extension

**One complete development transfer was demonstrated; reliable counter transfer remains unqualified.** The tote was carried 2.57 m to the existing kitchen counter and released stably in 114.5 simulated seconds. The recorded-state video is `outputs/g1-counter-transfer-20261212/video-dev20/counter-transfer.mp4`. This was repeated on development seed 20; it is not a reserved-case success.

| Counter task | Development | Reserved | Reserved falls / drops |
|---|---:|---:|---:|
| Original frozen baseline | 0/3 | 0/5 | 0 / 4 |
| Selected candidate 9 | 1/3 | 0/5 | 0 / 1 |

Four selected-candidate reserved starts failed before sustained grasp; one carried 2.574 m but lost support before valid placement. The required 4/5 gate was not met. The 12-candidate budget is exhausted, with no tuning after selection and reserved evaluation. All 25 formal trials and 10 exploratory/repeat recordings are retained. The baseline reserved evaluation ran blind while development finished; its results were inspected only after candidate 9 was frozen. Full metrics are in [`g1-counter-transfer-20261212.json`](/docs/benchmarks/g1-counter-transfer-20261212.json).

The experiment changed bounded task references, grasp geometry, timing and loaded placement, not model weights, gains, physics, furniture or grader thresholds. Contact inspection of development seed 21 found a finger on the tote rim. The remaining pickup sensitivity needs explicit contact acquisition and recovery; an unloaded wrist-position target does not establish a grasp. The successful carry is useful evidence of feasibility, not evidence that the whole task generalizes.

The counter route extends the existing ToteProgram and Holosoma task, with explicit apartment-to-observation frame conversion and a 150 s limit. There is no new blueprint or controller. The live stack failed pickup at the correction guard. A separate recovery fix now cancels an infeasible task reference without latching a policy fault, retaining normal hold and gripper ownership. The same live rejection was reproduced after that fix with no fault and an upright robot. Focused recovery/coordinator tests passed 143 cases; targeted mypy and commit checks passed. The preceding counter integration passed 218 focused tests.

The frozen evaluator revision is `14a19244ae`; the recovery runtime revision is `7a04c8cb57`. The official framework export is explicitly experimental and kept outside active installed skills. The existing Stats experiment exposes the failed qualification. Both live attempts were recorded through EpisodeMonitor, but neither completed the transfer. Desktop/headset input was not revalidated. The final live stack was restarted upright in hold, with no fault and all three cameras publishing from one shared renderer scene.

Real capture and deployment remain explicitly deferred until the office visit. Truth observations, temporary native-library overrides and unfinished scene-asset packaging still limit transfer and shipping readiness. The inherited tracker branch is a checkpoint, not a merge-ready main PR. Detailed evidence, experiment notes and the separate counter archive are under `outputs/g1-counter-transfer-20261212/`.

The following sections preserve the earlier short-transfer experiment and initial failed counter probe as historical evidence. Their 5/5 short-transfer result does not qualify the counter task.


## Acceptance correction, 12 December 2026, 16:28 CST

The user explicitly deferred real-workspace capture and real-robot deployment until the office visit. Those are later phases, not blockers to today's simulation work. The user rejected the 16 cm same-table transfer video as insufficient: acceptance requires carrying the tote to an existing separate countertop or table, placing it, and releasing it. The historical 5/5 result is a grasp-and-placement subskill baseline only; it does not satisfy this task.

One separate counter-transfer feasibility probe used the existing kitchen counter at world [-0.91, 2.56, 0.9125] metres, about 2.5 metres from the source tote. The scene, controller gains, policy weights and physical properties were unchanged. It grasped and lifted the tote, attained 0.624 m of supported horizontal displacement, then lost robot support while airborne (one drop). No robot fall or human intervention occurred. The program later terminated in carry with "Cumulative world-reference correction bound exceeded" after 99.50 simulated seconds. Neither reaching the counter nor placement was achieved. This is a failed feasibility attempt, not a held-out result. The cause of grasp loss has not yet been isolated; the correction guard is a termination condition, not proof of the underlying cause.

Raw metrics, mem2 recording, exact plant model, candidate digest, route driver and protocol are preserved under outputs/g1-counter-transfer-20261212/. The manifest's destination_support root prefix /apartment was not verified; only Kitchen/counter_right and its authored geometry were verified. Do not treat that metadata string as a validated USD prim path. The original driver and manifest remain unchanged for provenance.

Next work: inspect time-aligned finger contacts, object slip, torso/wrist tracking and motion at first support loss; improve loaded carrying through the existing Holosoma target interface; qualify actual counter placement on fresh frozen cases. Do not weaken the evaluator or move the counter closer. No production counter-carry command has been installed. The existing live sim was not driven by this isolated probe. Original work budget ends 16:30 CST; the requested carry task remains incomplete.

---

**Simulation improvement demonstrated; the complete real-to-sim-to-real goal is
not complete.** The frozen candidate completed grasp, lift, short carry, placement
and release in all five reserved simulation trials. The original baseline passed
none. This is an empty-tote transfer beside a table, using simulator-truth object
and pelvis observations. The same candidate subsequently completed two transfers
in the normal live worker stack, including one using Point-LIO pelvis estimates.
It does not establish walking carry, stacking, browser/headset acceptance,
object perception or real-robot transfer.

The machine-readable evidence is
[`g1-tote-learning-loop-20261212.json`](/docs/benchmarks/g1-tote-learning-loop-20261212.json).
Local recordings, the exported skill, video and the portable evidence archive are
under `outputs/g1-learning-loop-20261212/`. The video `heldout-10.mp4` renders the
original recorded states; it does not rerun or rescore the physics.

## Measured result

| Candidate | Development seeds 0–2 | Reserved seeds 10–14 | Falls / drops / interventions |
|---|---:|---:|---:|
| Frozen original world-target baseline | 0/3 | 0/5 | 0 / 0 / 0 |
| Candidate 16, tilted transfer with bounded feedback | 3/3 | 5/5 | 0 / 0 / 0 |

The protocol was declared at 13:33 before search: at most 24 candidates, 60
simulated seconds per trial, three development seeds and five reserved seeds.
Sixteen candidate slots were used, including the baseline. Exploration used
development seed 0. The selected candidate was confirmed on all three development
seeds, frozen, then evaluated on the reserved seeds. A separately frozen baseline
control session used the same reserved conditions and evaluator hashes. There was
no candidate tuning after the reserved evaluation.

The physical gates require sustained bilateral opposed-finger contact, at least
5 cm clearance of the tote's lowest collision point for 0.5 s without table
support, at least 15 cm horizontal transport while held, and a released placement
within 3 cm per axis and 0.15 rad, stable for one second. A fall, drop, excessive
joint speed, missing observations or task timeout fails the trial. Time-based
program completion alone is not success.

The winner's reserved trials took 42.52–47.72 simulated seconds. Their maximum
unsupported clearance was 5.9–9.0 cm and supported horizontal transport was
18.0–23.2 cm. The original baseline never established sustained bilateral grasp.
All 16 formal trials, five later sensitivity probes and 17 exploratory result
records are indexed, including the invalid changed-spawn attempt. Separate logs
retain infrastructure failures and retries. Exploratory driver versions were
hashed, but not every old source snapshot was retained; formal trials use
committed source and immutable candidate snapshots.

## What improved

The agent changed the task's reference program, not policy weights or physics.
The initial geometry assumed the wrong effective finger contact location. Actual
Dex1 contact surfaces extend roughly 11.9–18.5 cm from the wrist; the tote's
collision height is 20 cm. The original one-second close plus half-second settle
also ended before the rate-limited gripper could traverse its full range, which
takes at least 1.63 s at the configured speed.

Corrected wrist placement and two-second closure established a grasp, but a
straight upward lift reached the wrist pitch limit. The retained program tilts
the empty tote by 25 degrees while raising its geometric centre by 17 cm, then
restores its original orientation for placement. Bounded feedback after settling
corrects wrist bias at lowering, carrying and placing. Candidate 13 lifted and
placed but transported only 11.6 cm; candidate 14 carried far enough but missed
placement. Candidate 15 added placement feedback and became formal candidate 16.
A scheduling defect that cut short a late correction was fixed and regression
tested before the formal source freeze.

## Sensitivity, separate from acceptance

The frozen candidate was challenged on development seed 0 without retuning:

| Tote mass | Effective sliding grip friction | Outcome |
|---:|---:|---|
| 0.85 kg | 0.5 | Complete workflow |
| 0.85 kg | 0.2 | Grasp recorded, no sustained lift |
| 1.275 kg | 1.0 | Complete workflow |
| 1.7 kg | 1.0 | Complete workflow |
| 1.275 kg | 0.5 | Only 3.45 cm clearance, failed lift |

These are assumed-property probes, not measured real calibration or additional
reserved successes. Mass changes scale the same rigid body's inertia; they do
not validate movable contents. The nominal tote material has sliding friction
0.38, while the finger material has 1.0. Equal-priority contact in the evaluated
MuJoCo configuration uses the larger value. Both contact surfaces were therefore
lowered in the friction probes. Changing only the tote would not test low-friction
gripping. This is consistent with the default contact mixing rule in the
[MuJoCo documentation](https://mujoco.readthedocs.io/en/stable/modeling.html#contact-parameters).

The practical implication is that visually reconstructing the room is
insufficient. Gripper contact surfaces, force limits, tote mass and contact
friction need independent measurement before claiming transfer readiness.

## Architecture and contribution ownership

The experiment uses the existing sim2 hardware composition, G1 motor coordinator,
Holosoma Global sparse world-target interface, Dex1 simulated hardware driver,
EvalRunner and mem2. The new `ToteProgram` only generates bounded wrist/torso
references and gripper openings. It cannot reset the plant, change weights or
gains, or change the evaluator. The isolated subject advances the physics clock
and uses synchronous local transports; this is explicitly separate from the live
worker and operator-input acceptance path. No runtime core, Zenoh, worker or
renderer source changed in this goal.

The subsequent live integration runs `ToteExecution` inside the existing
Holosoma task's 50 Hz control tick. Body references and both Dex1 hands use the
coordinator's existing output-list contract and typed hardware connections. The
`G1Dex1MotorCoordinator` subtype adds hand ports to the same coordinator instance
and worker; it is not another control process. Each execution has an identity,
candidate digest, terminal cancellation state and a 60-second deadline. Stop,
mode changes, drive commands, changed manual gripper intent and faults interrupt
the program. No client command-publishing loop or new blueprint is required.

`start_tote_transfer` requires a fresh object observation in the root observation
frame, both hands, an active controller and the evaluated approach geometry. The
bounded frame adapter permits planar translation and yaw while rejecting a
different support height, distant approach or destination outside this 16 cm
transfer. The command is currently restricted to GlobalMocap in simulation.

The experiment reused the team's autoresearch `Session`, `CommandEvaluator`,
budget, candidate snapshots, freeze and skill export APIs from
[PR #5513](https://github.com/dimensionalOS/dimos/pull/5513), pinned at
`c1581e189f`. That feature runs in its own Python environment and invokes the G1
evaluator environment through the JSON command protocol. It is an explicit
temporary feature dependency, not a copied learning framework.

The following contributions are independently reviewable against `main`:

- [dimOS #5798](https://github.com/dimensionalOS/dimos/pull/5798): command-protocol
  bridge to existing eval suites; eight focused tests include real subprocess
  stdout isolation and development/reserved selection.
- [dimOS #5799](https://github.com/dimensionalOS/dimos/pull/5799): physical grasp,
  lift, transport and released-placement grading; 41 focused tests, including
  actual MuJoCo contact observations and mem2 integration, plus targeted mypy.
  This extraction includes later malformed-threshold validation; the frozen
  experiment still names its original exact source hashes.
- [Spatial Desktop #6](https://github.com/Nabla7/dim-spatial-desktop/pull/6):
  read-only experiment inspection and export in Stats. Four Deno tests, the
  Stats drawing/interaction regression, type checks, app manifest/start checks
  and Nix packaging pass. The main-based PR excludes native visionOS changes.

The G1-specific program, scenario and sensitivity suite are on
`pim/feat/g1-tote-learning-loop`, above the existing tracker integration history.
That branch remains an integration checkpoint, not a claim that the inherited
whole stack is ready to merge. Existing unrelated dirty work was preserved.

Live integration revision `0e08bb606d2eedc34fbb15ddf3faadedeece33e7` passed 210
relevant tests spanning finite execution, Holosoma, coordinator composition,
policy handover and SONIC, plus five registry tests, targeted mypy and pre-commit.
These are deterministic/backend checks, not a substitute for headset testing.

Holosoma is a declared, pinned dependency on `Nabla7/holosoma` revision
`d23af9b89225f1d99ab758ba571a638b12dc6ae7`. Its native sparse interface and macOS
packaging are existing contributions in upstream
[PR #348](https://github.com/amazon-far/holosoma/pull/348) and
[PR #347](https://github.com/amazon-far/holosoma/pull/347), respectively. They are
not yet a merged upstream package. No Holosoma source changed during this goal.
The released GlobalMocap checkpoint SHA-256 is
`b33d87e09bce1db6ec0d25bed8322de7f677b26646f5d9ea43000c54cd50cd14`.

## Reproduction and asset boundary

Formal evaluations used dimOS revision `0e59ed807c308062881e0b26744eb0abd89682c1`.
The benchmark records hashes of the evaluator, protocol, reference generator,
driver, composed scene and compiled model. The exported simulation skill is
`skills/g1-empty-tote-transfer-sim-v1/` inside the evidence directory. Its candidate
SHA-256 is `5d32b3f63b208a079eb8d2f498318d7d1af793c6b1b798d2490d27150bb61fb2`.

With that revision and its declared dependencies and assets installed, normal
`dimos evals run` uses suite `dimos.evals.suites.g1_tote`, subject
`dimos.evals.agents.g1_tote`, and `--set candidate=` pointing to either the
baseline or tilted-transfer JSON in `dimos/evals/suites/g1_tote_candidates/`.
The command adapter supports one declared split/index per trial. These published
seeds can reproduce the result; a new optimization must reserve new conditions.

### Replaying on the current Sim2 stack

Use the [G1 setup](/docs/usage/sonic-webxr.md) with the additional
`--extra holosoma` dependency group for Holosoma. The live blueprint
submits scheduled actions to the physics worker. The offline evaluator
explicitly advances the same MuJoCo implementation between observations.
Both use the same mounted joint names, effort and contact fields.
The evaluator also has direct access to simulator state for scoring.
An old candidate records the dependency and model hashes it was built
with. Keep that artifact intact. Repackage its program with the selected
revision and lockfile before evaluating a new runtime. Historical scores
above apply to their original revisions.

The current stack reads the following content-addressed archives through the
[dimOS data store](/docs/development/large_file_management.md). They have
been verified against local sources. Fetching on a new machine depends on
bucket publication or a populated store.

| Archive | Contents |
| --- | --- |
| `3de0e5e83260bcdfa75431b7493e6e5b/kitchen_living_usd` | [Kitchen, physics and textures](/dimos/simulation/scenes/kitchen_living/README.md) |
| `c16b0a70d6f24c9b01f1e9ba95b65754/g1_tote_walk_lift` | Tote walk and lift |
| `99f5e66a2cc244f4c68da3aa557dc0a7/g1_learned_reference` | Reference motion and operator initialization |
| `64e90b20e8c30625aa3eec8b9e729ca4/g1_hgpt_walk_transition` | HGPT walk transition |

The formal offline evaluations ran without a native-library override. The live
blueprint still uses the pre-existing `native-diagnostic` directory for
Point-LIO and voxel-ray-tracing libraries. It contains no Holosoma replacement,
but that live launch is not a clean-package deployment verification. A later
audit hashed both diagnostic executables and confirmed that the normal native
`result` paths were absent. The canonical Nix dry-run preflights fetched
dependency inputs but did not return a complete plan within ten minutes; the
agent cancelled those checks without changing the running binaries. This is an
unfinished verification, not evidence that the declared build is broken.

## Live worker evidence

The unchanged frozen candidate was exercised through the existing gateway and
control coordinator. These checks are separate from the reserved evaluation;
they do not increase its sample count. Detailed stream statistics and artifact
hashes are in
[`g1-tote-live-20261212.json`](/docs/benchmarks/g1-tote-live-20261212.json).

| Root input | Program duration | Final tote X/Y error | Minimum sampled pelvis height |
|---|---:|---:|---:|
| Simulator truth | 47.09 s | +9.43 / -1.04 mm | 0.760 m |
| Point-LIO | 42.94 s | +9.23 / -7.40 mm | 0.758 m |

Both recorded executions reached release and finished without a control fault.
The live snapshot lacks solved finger and table contact forces, so
`physical_success` remains unknown. Observed placement and program completion
are not presented as the full physical grade used by the frozen evaluation.
An earlier prototype also completed, but its exact intermediate source was not
preserved and it is not counted as a committed-version acceptance run.

All three cameras recorded approximately 9.97 Hz, with maximum sample gaps of
104 ms and 106 ms respectively; body commands averaged 49.98 Hz. Both hand
position-command streams and all three camera calibration streams were recorded.
The corrected truth run retained matching provenance for all 2,363 recorded body
commands, with one additional metadata sample lacking its motor sample. Point-LIO
retained 2,158 of 2,158 with no additional metadata. This does not claim lossless
publication. The prototype exposed mixed hand/body metadata coalescing on a
latest-value stream; the coordinator now keeps body provenance separate and
records actual hand position commands independently.

Point-LIO used simulator truth once for initial alignment, then estimated the
pelvis throughout the transfer. Across 857 capture-aligned estimate/truth pairs,
position error was 3.82 mm median, 5.78 mm at the 95th percentile and 35.42 mm
maximum. Capture timestamps differed by up to 14 ms, so the comparison includes
timing error. The tote observation still came from simulator truth. This is one
synthetic-scene check, not qualification of real localization or object tracking.

A separate cancellation check started a transfer, invoked the existing
`stop_motion` RPC during its raise phase and observed the same execution remain
cancelled without another segment for five seconds. This tests the gateway
boundary, not a physical Desktop or headset input. Browser automation became
unavailable during the final inspection, leaving that acceptance path untested.

The committed truth and Point-LIO runs explicitly started and saved episodes in
the existing recorder. The local evidence directory contains all three recorded
camera videos for each run, raw mem2 databases, journals, cancellation evidence
and the localization comparison. The original frozen archive is unchanged;
the live supplement has a separate manifest and checksum. The official
autoresearch export `skills/g1-empty-tote-transfer-sim-v2/` names both the frozen
evaluation revision and live runtime revision, retaining the same candidate.

## Remaining work for the real-to-sim-to-real goal

**Live execution exists; operator acceptance remains incomplete.** Validate the
same cancellation and ownership behavior at the Desktop/headset input boundary,
including interruption between segments, stale observations, recording bindings
and the shared emergency stop. Preserve the deterministic regressions and report
which physical-input paths were actually exercised.

**Observation qualification is also unfinished.** The GlobalMocap model requires
world pelvis pose and velocity. The frozen evaluation supplied simulator truth;
the live estimated-input check is described above. The existing
Point-LIO Global configuration is explicitly restricted to simulation
qualification with a truth-based initial alignment. It is not a qualified
real-world localization path. The tote pose likewise came from simulation;
camera-based object localization has not been exercised for this skill.

**No current workspace reconstruction or real trial was completed.** No new
tote-workspace capture was supplied during this run. The saved robot SSH address
timed out and Tailscale was stopped on the Mac at the read-only access check.
The historical Shenzhen office reconstruction is reusable prior work, but is
not evidence of the current task layout. Consequently the real success rate
and transfer gap are unmeasured, not zero.

For the next capture, preserve calibrated camera frames and timestamps,
intrinsics, wrist/head extrinsics and distortion, joint states, IMU and the
localization stream in mem2. Include views around the tote handles and table,
a measured scale reference, tote and handle dimensions, table height, mass,
gripper-pad condition and force/position calibration. Video can constrain
geometry and appearance; it does not identify mass or friction by itself.
Record each reconstructed property as measured, estimated or unknown with its
evidence. Compare camera reprojections and collision clearances before running
the frozen program, then evaluate plausible uncertain-property variations.
Keep evidence-driven calibration separate from task changes and reserve new
cases for any subsequent improvement cycle.

After the live checks, the same Global blueprint was restarted at the evaluated
tote approach with truth localization. The actual snapshot confirmed an upright
robot (pelvis 0.768 m), hold mode, no fault, an idle tote execution and all three
cameras publishing from one renderer scene. A later browser refresh visibly
showed the robot, map and camera, but native pointer automation rejected the
Control-panel click with `windowNotFoundAtPosition`. No diagnostic command loop
remains.
An earlier browser keyboard-focus mistake briefly started an idle episode; it
was stopped and saved in `session_g1_sonic_20261212_134422.db`, outside task
metrics. No real robot commands were sent by this goal.

A later read-only availability check connected the Mac's existing Dimensional
Tailscale profile. Both named G1 peers were offline: `g1-edu` was last seen at
08:42 CST on December 12, and `g1-china` on December 7. The Mac's original personal
profile and stopped state were restored. This establishes a hardware-availability
block beyond the earlier observation that the local VPN was stopped; it does not
remove the separate observation, calibration and deployment engineering gaps.
