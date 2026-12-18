# Learn a two-bench packing routine in Sim2

The G1 starts at a floor mark. A thin blue tote on the first worktop contains five upright pumps. A square pump is beside it. One hand inserts the loose pump. Both hands pinch the rim and carry the six bottles across the aisle, turn, set down and retract. The public example creates the station from primitives. It needs no phone video or private map.

Practice runs a local Sim2 plant on a virtual clock. SONIC and Anchor receive the same measured observations, program stages and Dex1 grasp commands. Each controller owns its planner, reference format, inference and gains. The [live simulation blueprint](#run-a-frozen-program-in-the-g1-blueprint) uses SONIC with independent Sim2, camera, tracking and control workers. The [bottle step](#bottle-to-tote-on-the-normal-sonic-blueprint) also connects to physical G1 sensors and actuators through the same blueprint.

## Run the public example

Use the locked environment from the same revision as the installed DimOS wheel. The initial setup downloads models. The example uses CPU inference, software RGB-D and a local MuJoCo OpenGL context.

```bash
uv sync --locked --no-editable --python 3.12 --extra real2sim --extra control --extra unitree --extra unitree-dds --extra cpu
source .venv/bin/activate
dimos-sonic-models --skip-motions
dimos-sonic-models --check --skip-motions

root="$(mktemp -d)"
python examples/demo_g1_packing.py "$root/fixture"
dimos autoresearch practice "$root/session" \
  --suite dimos.evals.suites.g1_packing --plan "$root/fixture/plan.json" \
  --revision "$(git rev-parse HEAD)" --lockfile "$PWD/uv.lock" \
  --candidates 3 --seconds 1500 --cpu-seconds 3000 --minimum-gain 0.1
dimos autoresearch status "$root/session"
cat "$root/session/comparison.json"
```

Run each practice session in a dedicated process. The stepped evaluator supplies local transports and a virtual control clock. Do not start a team blueprint, connect to a robot or run it inside a long-lived application. The solver advances ten 2 ms intervals per control tick independent of the wall time to render, record or infer. Timing measurements in this test cannot establish a live command deadline.

The fixture directory holds `room.usda`, `map.npy` and `plan.json`. The plan uses local absolute paths. Retain all three files. The body model and recordings referenced by each result live in the DimOS state directory. Keep several GB of local disk available. A closed run can be archived with `archive_evidence`. The binary model, recording and textures can reveal the layout of a private station.

### Compare controllers

Build the optional [Anchor CPU runtime](../../examples/g1_anchor/README.md) on Apple Silicon after reviewing the upstream license terms. Keep the models and executables outside the wheel. Use the same plan, plant and budget in two independent sessions.

```bash
export DIMOS_ANCHOR_RUNTIME="$HOME/.cache/dimos/anchor1"
dimos autoresearch practice "$root/anchor" \
  --suite dimos.evals.suites.g1_anchor_packing --plan "$root/fixture/plan.json" \
  --revision "$(git rev-parse HEAD)" --lockfile "$PWD/uv.lock" \
  --candidates 3 --seconds 1500 --cpu-seconds 3000 --minimum-gain 0.1
```

The Anchor suite binds that runtime to both the proposer and the evaluator. Each artifact identifies its controller, model digests and command contract. Pass the same directory as `anchor_runtime=Path(...)` when reopening an Anchor candidate or replaying raw observations. The physics replay uses recorded motor commands and the plant.

Compare corresponding case IDs. Report bottle insertion, two-hand lift, loaded walking and set-down separately. Count an interrupted or failed grasp in the whole-task denominator. The loaded walking metrics only describe intervals with the tote airborne. Two practice sessions measure the effect of the complete controllers including any learned program differences. To isolate a controller change, freeze the same numerical program for both and change only its variant and matching runtime.

### Interpret the comparison

The public plan uses two development layouts and one reserved pair. One pair cannot establish a population gain. Read the actual paired result and the independent contact report before drawing conclusions. A different checkpoint, machine or package version requires a fresh measurement.

Read `candidates/NN/results.json` and `candidates/NN/trials/*/attempt.json`. An exception, a blocked action, failed contact and failed verification have different meanings. See [workspace practice](g1-workspace.md) for controlled recovery, regrading and export. Repeating the same practice command first checks recorded evidence. Use a new sealed session after changing the implementation, metric, physical setup or sampling distribution.

### Require body drive margin or a closer landing

Use a fresh plan and session for a different objective. For example, run the previous commands with `python examples/demo_g1_packing.py "$root/fixture" --require-drive-margin --placement-mm 10` in place of the fixture command. Allow four candidates and up to 2,500 evaluator wall seconds and 5,000 CPU seconds for this small example. The reserve still has one pair.

* `require_drive_margin` compares the PD and feedforward torque requested at issue time with each joint's modeled effort limit. Peak tracking error is reported separately. It also checks for force clipping at each 2 ms body solve after the first two seconds. Finger efforts have their own actuator limits. Test their available force separately.
* `placement_tolerance_m` can tighten the 25 mm physical placement gate. A settled 14 mm landing can count as a delivery and miss a 10 mm precision objective. Both requirements are fixed across all cases in the plan. Read `qualification_issues` in `metrics.json` for these conditions, `issues` for the base physics, and `failure` with `execution` for the action receipts.

## What changes during learning

| Owner | Responsibility |
|---|---|
| `dimos.autoresearch.Session` and `dimos.evals.autoresearch` | Allocate candidate and trial IDs, enforce budget and split, freeze the comparison, verify evidence and gate export. |
| `dimos.evals.suites.g1_packing` | Validate a fixed plan. Propose a constrained program change from verified development evidence. Keep already solved cases. |
| `dimos.robot.unitree.g1.packing_artifact` | Bind the typed program, model, contract, software revision and lock to a portable candidate. Loading a bundle cannot execute submitted Python. |
| `PackingSubject`, `ContextualSkills` and the orchestrator | Discover the available actions, run `load` then `deliver`, and retain separate receipts. The subject can use only an isolated `PackingEnvironment`. |
| `G1PackingSkills` | Own the site, program, inventory, paired shaft measurements and skill receipts. `PackingReference` converts those measurements and the latest `BodyState` into a `BodyTarget`. |
| `PickupWorker` | Run the optional depth model in a dedicated process. Return wrist offsets, descent rate and opening to the active grasp. |
| `G1Dex1MotorCoordinator` and `SonicDex1Task` | Route operator input and the latest typed target. Apply wrist IK, SONIC tracking and both Dex1 commands on the motor tick. The separate stepped Anchor comparison uses `AnchorPackingTask`. |
| `PackingEnvironment` and `PackingAudit` | Reset the physical world once, gather independent contact and pose measurements, check the issued drives and replay the recorded plant. |

The recipe starts at a centered pinch. Evidence of non-pad support or inadequate pad load selects a small change in pinch offset, yaw and roll. A previously observed coupling adds 10 mm of lateral placement correction to the first such proposal. With the drive requirement enabled, evidence of high tracking demand can select a compact 18-step gait with a measured-state gravity term. This is a second hand-authored prior. For supported deliveries with a systematic landing error, the recipe estimates the coordinate-wise median signed error from development trials and subtracts it from the placement bias. A single update is limited to 10 mm per axis and the resulting bias to 16 mm. The independent physical audit uses simulator truth. The policy sees measured inputs only. It can stop without proposing. The checkpoint, sensed inputs, environment and score stay fixed. This is feedback-driven program improvement with a hand-authored search prior. It makes no claim of neural training.

Each development layout keeps its place in the comparison. If a trial stops before a usable carry, it remains a failure. The proposal rule can still use contact or demand failures from other layouts. It records how many carries informed the proposal and retests the entire set. A stopped trial supplies no evidence about the force of a grip that never happened. No revision is inferred from stops alone. A session must still pass every development layout before it can open its reserved pairs.

### Observation boundary

The pilot knows the two work surfaces, floor mark, nominal tote dimensions, insertion pattern, destination and registered survey. It gets measured joints, IMU, a 25 Hz simulated MID360, head RGB-D on demand at 120 ms intervals and paired jaw readings. Registration uses the static map, a mark-based heading prior and the moving waist transform. Short inertial updates propagate between fixes. Older measurements retain their acquisition stamps. The pump and rim estimators require a clear compatible pickup pocket and recent views. The final release also needs visible inventory and unloaded jaws.

The Sim2 reset and grader know the actual prop and body poses. The pilot and grader share a process. Recorded sensor replay verifies their data dependencies. Run only trusted software and archives. For a sensor-only reproduction, set both `record_scans` and `record_cameras` on a plan entry **before** freezing. For a completed episode, verify it in a fresh process with its original reviewed map and ZIP. Use trusted archives only. Standard recordings contain serialized Python records.

```python
from pathlib import Path
import sys
from dimos.evals.agents.g1_packing import replay_sensors
from dimos.memory.store.sqlite import SqliteStore

recording, candidate, survey = map(Path, sys.argv[1:])
with SqliteStore(path=recording, read_only=True) as db:
    print(replay_sensors(db, candidate, survey))
```

Sensor replay must reconstruct the commands and tracker inputs without reading poses, inferred odometry, contacts, scores or a plant. Dynamics replay tests the other direction. It verifies the recorded motor commands and finger calibration against every applied drive, restores the initial integration state and independently measures contacts and final placement. Here is a portable receipt check for a completed session, run as a script with the session directory and a fresh destination.

```python
from pathlib import Path
import sys
from dimos.autoresearch.artifact import digest
from dimos.autoresearch.session import Session
from dimos.evals.autoresearch import archive_evidence, load_cases, regrade, select_case

root, out = map(Path, sys.argv[1:])
session = Session(root)
plan = root / "plan.json"
cases = load_cases("dimos.evals.suites.g1_packing", plan, digest(plan))
for number in session.candidates():
    for trial in session.results(number):
        case = select_case(cases, trial.split, trial.index)
        receipt = archive_evidence(trial.evidence, out / str(number) / case.id)
        assert regrade(case, receipt) == trial.score
```

## Bring a reviewed station

Start with the plan generated by the example. `PackingSite` checks opposing edges, clearance and reach. Use level, metric, Z-up USD with a `/world/spawn` mount. Specify two work surfaces, the actual floor and support geom names, the tote root and bottom, a separate loose bottle and five separate previously packed bottles. Prop roots use their bottom centres. A single welded load, a solid bin, an unregistered surface, a different bottle shape or another opening pattern needs a different task review. The initial seven movable bodies are staged only on reset.

Keep scene and survey revisions separate. `scene_revision(scene_usd(path).with_hashes())` binds the USD and referenced assets. Hash the premap file itself. A separate static ray survey of the same model exercises geometry and timing without establishing real localization accuracy. Verify actual sensor extrinsics, map-to-bench alignment, bottle and tote mass, jaw range and load-dependent contact behavior independently. The default `station` integration profile and `as_imported` control are separate experiments. Never combine solver profiles in a paired comparison.

Use `source_height_error_m` and `destination_height_error_m` to test uncertainty in the desk survey. A positive value means the pilot believes that support is higher than it really is. These biases affect the observed station and its sensor replay. They never lift the worktop, change reset heights or change the support and placement tests. For an actual change to a table, revise the USD and its reviewed site first. Do not equate synthetic biases with measured error bounds.

The binary score requires a two-pad bottle lift of at least 120 mm, an inserted bottle supported for at least 0.5 s, tote pickup of at least 80 mm, six retained loads, continuous four-pad support and a supported landing within 25 mm. All four carrying pads must each retain at least 1 N. Additional support, falls, excessive slip, missed steps, invalid drives and incomplete verification fail independently. Inspect `packing_score.py` for the full definitions and measurement windows. Keep `delivered`, action success, physical grade and the comparison decision separate.

The physical grade limits **applied** joint effort. A clipped actuator can still pass it. For transfer review inspect the full requested torque `kp * (q_target - q) + kd * (dq_target - dq) + feedforward` against every motor limit. Check actual tracking offsets and the installed commissioning rules separately. Neither simulated delivery nor artifact export can qualify a motion, switch a gripper out of feedback-only, or test real network delay, the emergency stop or headset controls.

## Confirm both supports before starting

To test the two surfaces before pickup, pass `--register-heights` to the example
or set `register_heights=True` in every `PackingConfig` in a plan. The default
keeps the original surveyed heights. For uncertainty studies,
`source_height_error_m` and `destination_height_error_m` bias the pilot's
prior separately from the simulator, reset and judge.

With this option on, the sensor path registers two non-overlapping windows
of twelve 25 Hz scans on the starting mark. Both surfaces must be visible
in each window. It excludes the central pickup strip, checks spatial coverage,
slope and dispersion of a level worktop, requires agreement within 3 mm and
limits shifts from the survey to 20 mm. The program locks both heights before
inventory. A failed or incomplete fit blocks the first action. The existing
RGB-D and release checks still apply at their own capture times. An independent
grading check requires all four estimates within 5 mm of the simulated surfaces.
These tolerances describe this task, with no field calibration implied.

For every recorded scan and camera capture, enable both `record_scans` and
`record_cameras`. `replay_sensors(store, bundle, survey)` reproduces a successful
request stream. To verify a recorded refusal or terminal controller failure,
pass the exact reason as `expected_failure=...`. It is compared after control
returns, never provided as sensor input. The original bundle, calibration,
survey, all inputs, commands and references must match. External cancellation
and changing which observations were published require their own event log.

## Bottle to tote on the normal SONIC blueprint

Select `manipulation=bottle` on `unitree-g1-sonic-wbc` for one loose pump
and a blue tote. This uses the same `ContextualSkills` actions, measured
`G1PackingSkills` program and dedicated `PickupWorker` on both backends.
The coordinator tracks body references and routes both Dex1 targets. The
routine ends after the release, withdrawal and recount at the first table.
The hardware default remains driving. `manipulation=full` also exposes the
two-bench actions on either backend. Physical timing, wrist calibration and
loaded delivery on hardware remain unverified.

Keep the following files together in a private input directory.

* `site.json` and `survey.npy` describe the two registered worktops, the
  floor mark, tote size and aligned point map. Start at the surveyed mark,
  facing the source. Both worktops must register. The insertion pocket
  must be free. The tote can start empty or partially filled.
* `program.json` is the reviewed SONIC program from the packing bundle.
  `adaptive.onnx` is its matching learned pickup graph. Compare the selected
  worker digest with the reviewed graph. The worker uses the selected
  hand. Include `wrist.onnx` and pass `--wrist` for eye-in-hand correction.
  Pass `--delivery` to prepare the five-action routine for `manipulation=full`.
* For hardware, `head.json` is a measured `Registration` from `torso_link`
  to `camera_color_optical_frame`, with translation in metres, rotation in
  XYZW order and axial depth bias in metres. The driver supplies the aligned
  color intrinsics. The depth worker converts 16-bit millimetres to metres
  and projects the measured wrist at the exposure timestamp. The two USB
  wrist cameras supply RGB. When enabled the worker selects the active
  wrist, resizes to 80 × 60 and estimates the chamber position relative to
  the fingers. The head supplies depth. A simulated grip does not establish
  the real camera intrinsics, exposure timing or mounting angle.

Run the preparation script on the target with that installation's Python,
the matching DimOS source revision, lockfile and SONIC models. It builds
the local candidate archive, config and saved routine without connecting to
devices. The config has absolute paths. Generating it on a laptop verifies
neither installation nor inference on a Jetson.

```bash
python examples/g1_pickup/station.py "$inputs" "$station" \
  --revision "$(git rev-parse HEAD)" --lockfile uv.lock --scene "$staged_usd"
dimos --simulation mujoco --transport zenoh --viewer none run unitree-g1-sonic-wbc \
  --choice backend=mujoco --choice scene=packing --choice policy=sonic \
  --choice manipulation=bottle --config "$station/sim.json"
```

For the hardware installation use a separate station directory. The second
command starts the **physical** SONIC stack. It uses the onboard MID-360,
pelvis IMU, encoders, RealSense, and real Dex1 drivers. There is no USD or
simulator clock in the hardware inputs.

```bash
python examples/g1_pickup/station.py "$inputs" "$station" \
  --revision "$(git rev-parse HEAD)" --lockfile uv.lock
dimos --transport zenoh --viewer none run unitree-g1-sonic-wbc \
  --choice backend=real --choice policy=sonic --choice manipulation=bottle \
  --config "$station/real.json"
```

Launching does not submit a task. In Spatial Desktop use **Arm Input**,
**Activate**, then **Routines → Saved → Bottle to tote → Review → Run once**.
The two steps are `pick(bottle)` and `place(tote)`. A measured grasp on the
chosen hand is required for handoff. Placement checks for one additional
packed bottle and no loose bottle. The two independently sampled shafts
retain their original timestamps. Home and recovery check both hands.
Use `packing_sensor_status()`, `packing_status()` and `pickup_status()` for
registration, hand evidence and policy decisions. Hardware modules omit
the simulation namespace `main/`. A hardware graph check alone cannot
establish tracking, contact, placement or latency on a physical G1.

### Record a calibration episode

For a short trial, add `--choice recording=calibration` to the SONIC
command above. For the learned wrist policy, prepare the station with
`--wrist`. The usual `recording=on` and `recording=off` options keep
the same control paths. The recorder runs in its own worker. Retain the
station config, program, model digests, survey and timestamps with the
SQLite recording. The recorder uses a timestamped file by default. To choose the file,
set `db_path` in the `main/g1sonicrecorder` section of the Sim2 config
or the `g1sonicrecorder` section on hardware.

| Signal | Measurement |
|---|---|
| `motor_command`, `policy_command_record` | Body request and policy provenance |
| `motor_write` | First successful submission per delivered body command. Join by SHA-256 of the LCM payload, preserving repeated timestamps. Read the host write interval, `kp_tau_scale` and `boundary` (`dds` or `sim2`). |
| `{side}_dex1_position_command` | Requested finger translation in metres for coordinated pickup |
| `{side}_motor_write` | Post-slew shaft target in radians and gains, stamped at submission |
| `{side}_motor_state`, `{side}_joint_state` | Shaft measurement and its derived finger coordinates. Both fingers share one motor. |
| `{side}_wrist_image`, `{side}_wrist_camera_info`, `workspace_depth` | Lossless wrist frames and camera metadata, with head depth in the surveyed workspace |

A successful submission confirms the SDK call or Sim2 publication. The
first measured response may come later. Compare command and feedback
coverage before fitting. Treat hand request joins as time associations.
Measure the jaw opening separately to check the encoder conversion.
Record unloaded reversals, closure on a known width and a loaded lift
as separate episodes. Reserve another interaction for evaluation.

## Run a frozen program in the G1 blueprint

Retain a reviewed `candidate.zip` from practice with its contract and model. Use
the exact locked Python environment and installed DimOS wheel for that candidate.
Keep the reviewed `site.json` (`PackingSite`), `map.npy` and the **staged**
`scene.usda` with its referenced assets in one directory. The USD must already
start the robot at the mark and the seven free bodies in their initial poses.
The regular simulator does not run the evaluator's reset code. Review the
candidate and scene digests before selecting them. A digest identifies a file,
it cannot establish that the station was set up correctly.

From the station directory prepare the run config and a normal saved routine.
Set the lidar seed to the one in the original run manifest.

```python
import json
from pathlib import Path

from dimos.autoresearch.artifact import digest
from dimos.orchestration.action_routine import Routine
from dimos.robot.unitree.g1.packing import PackingSite
from dimos.spec.actions import Action

root = Path.cwd()
site_path = root / "site.json"
site = PackingSite.model_validate_json(site_path.read_bytes())
bundle = root / "candidate.zip"
routine = Routine(
    name="Load and deliver",
    steps=(
        Action(verb="load", target=site.roles.item),
        Action(verb="deliver", target=site.roles.destination),
    ),
)
saved = root / "routines"
saved.mkdir(exist_ok=True)
(saved / f"{routine.digest}.json").write_text(
    routine.model_dump_json(indent=2, exclude_none=True)
)
config = {
    "surveyedroom": {
        "scene_file": str(root / "scene.usda"),
        "scene_sha256": site.scene_sha256,
    },
    "main/lidar/livoxsim": {"seed": 415},
    "main/g1packingsensors": {
        "site_file": str(site_path),
        "survey_file": str(root / "map.npy"),
    },
    "main/g1packingskills": {
        "site_file": str(site_path),
        "packing_bundle": str(bundle),
        "packing_sha256": digest(bundle),
    },
    "main/contextualskills": {"routines": str(saved)},
}
(root / "sim.json").write_text(json.dumps(config, indent=2))
```

```bash
dimos --simulation mujoco --transport zenoh --viewer none run unitree-g1-sonic-wbc \
  --choice backend=mujoco --choice scene=packing --choice policy=sonic \
  --choice recording=off --config "$PWD/sim.json"
```

Use the same Zenoh domain in Spatial Desktop. The simulated robot balances
at the starting mark while the measured worktops and bottle inventory become
available. If initial scan timing is interrupted, the sensor discards both
incomplete windows and acquires two fresh windows. A rejected fit stays
rejected. Neither a running action nor a lost root estimate is resumed. Starting the blueprint never dispatches the routine. Select
**Arm Input → Routines → Saved → Load and deliver → Review → Run once**.
The second action requires a successful first receipt and a fresh observation
of the loaded tote. Cancellation interrupts the sequence and leaves the scene
as it is. See the recovery instructions below before starting a new trial.
Select `recording=on` at launch to use the normal recording controls. The
recorder buffers up to 16 incoming body commands and policy records on each
of its own subscriptions. The body still consumes only the latest command.
Recording is best effort. Check sequence continuity and the command digests
before treating a recording as a complete trace.

`main/g1packingsensors` matches simulated lidar to the premap using time-aligned
IMU and joint measurements. It reads registered RGB-D frames at the requested
poses. `main/g1packingskills` binds the program and checks measured shaft
feedback. `main/ControlCoordinator` publishes body state and consumes the latest
target at 50 Hz. Operator input supersedes outstanding skill targets.

To migrate a station, move `site_file`, `packing_bundle` and `packing_sha256`
from the old coordinator config to `main/g1packingskills`. Leave the sensor
site file in place. Repack the selected program against the installed sources
and update its digest. For learned bottle pickup, put the matching
`pickup_onnx` path under `main/pickupworker`. Omitting it keeps the original
program's grasp. `pickup_status` reports the worker PID and decision count.
`packing_sensor_status`, `packing_status` and `main/contextualskills.list_actions`
expose registration, observation freshness and the routine's receipts. Simulator
truth on the comparison stream is for independent inspection. An action receipt
alone cannot establish pad contacts, motor headroom or physical transfer.

### Compose the actions

Use the current revision and target IDs from `list_actions`. A caller can
pick the loose bottle, place it in the tote, pick up the tote, carry it to
the destination and place it there. See the [five-step example](../../examples/g1_pickup/README.md#use-the-skills-in-simulation).
Each action has a separate receipt. While waiting for the next action the
same execution holds the grasp and monitors the measured fingers. Losing
contact removes the option to continue carrying. The existing `load` and
`deliver` routines remain available.

### Drive to the pickup

Use WASD or the pad to drive SONIC. Release the input before starting an
action. The skill provider can request an approach using the measured
stance and the observed table. Walking remains under the SONIC planner.

Load measures the tote and loose pump separately. It chooses the hand on
the bottle side, checks finger clearance and the open pocket, and computes
a stance from the edge and both reaches. From an offset or oblique stance
it takes two or four steps. A recent stable rim in the capture history can
guide an empty turn. Two new complete views after landing must agree before
the arms reach. If the turn reveals a different working side, the robot
can reposition before checking again. Deliver measures the loaded tote anew.

This supports a local approach in a clear aisle. Both feet must be grounded
and the planned ankle moves must fit within 34 cm. The tote still has to
lie along the edge with the known pocket open. The receiving patch remains
fixed. Check the action reason for reach, sightline or clearance problems.
Selecting Walk during alignment or the initial arm raise cancels that
attempt. Once the hands are empty and the camera has reacquired the load,
start a new attempt explicitly.

### Home and interrupted runs

In the simulated packing blueprint, **Control → Arm Input → Home** is available
in both panel sizes, including while a routine is running. It stops the current
motion and brings the arms to the policy stance at the current position and
heading. It never commands a walk to the first bench. **Cancel Home** holds the
current targets. Press Home again to finish an interrupted pickup withdrawal
if the pose and grip still match. Start the next action explicitly.

With free hands the controller first withdraws extended wrists above the rim,
then lowers them beside the body. It checks the resulting wrist positions and
orientations. Gripper commands stay unchanged. A completed Load still permits
Deliver after Home. If either wrist is low, Deliver raises both hands before
reaching across the bench. Home after delivery leaves the tote on the second
bench and preserves the delivery result.

During a bottle pickup, **Cancel** alone holds the targets, including the
fingers. Home can interrupt the pickup directly or follow Cancel. Before
lift, the existing recovery path checks the registered starting stance,
measured hand states and estimated pad position against the observed target.
The head camera may be occluded and there is no direct support-force sensor.
The controller opens in place, waits for both shafts to stay open, slow and
unloaded, then backs out. Load becomes available again only after both wrists
return and the camera confirms five packed bottles and the separate bottle.

A possibly suspended object, stale feedback, a latched fault or an emergency
stop can prevent movement. Check the reason in Control. To restore the
original scene in Sim2 use **Control → Expand → Restart Stack → Confirm
Restart**. This resets the whole scene. Home never clears a fault.

`main/g1packingskills` exposes `home_arms`, `get_arm_home_status` and
`cancel_arm_home(execution_id)`. The contextual `recover` step remains
available to programmatic clients when the supported pickup can be undone.
Spatial uses the persistent control for the same operation.

### Simulated sensor time

A live Sim2 world publishes its startup Unix offset from the host monotonic
clock in `simulation_config`. Mounted sensors and the packing controller use
that clock for acquisition and age calculations, so a calendar correction
cannot manufacture a gyro gap or refresh an old observation. The simulation
step counter and the offline evaluator retain their own time bases. A real
gap in acquisition or stale localization still stops control.
