# A privileged first grasp over SONIC

This is a simulation practice example. It asks whether a correction made from an exact state actually improves a physical pickup. The controller reads the simulated pose of one designated bottle and wrist. It has no hardware entry point.

The reference is the first right-hand Amber01 reach from the empty-tote experiment. The existing camera and packing programs supply one nominal motion. During practice we replay its **body requests**. At every tick the current simulated encoders, IMU and grippers feed the ordinary G1 coordinator. Wrist IK, frozen SONIC, Dex1 and all ten MuJoCo substeps run again. The replay omits the camera, mapping and action-selection loop. This can test the action a teacher proposes for a particular reach. It cannot test how a robot chooses a bottle or estimates its pose.

## Owners

* [The delivery example](../g1_pickup/delivery.py) optionally saves a full-precision tape at the body reference boundary. The original delivery path has no new dependency.
* [The headless loop](sonic_branch.py) reuses the existing stepped G1 evaluator, communications and clock. A mark belongs to one process and one compiled plant. It preserves the solver warm start, motor gains, pending planner response, SONIC history, IK continuity, held requests and finger ramp. It uses private controller fields, so recheck exact replay after controller revisions. Reset options in this example are spatial offsets only.
* [The grasp](grasp.py) owns the reference indices, physical targets, feature and action units, excitation and probe score. [The comparison](compare_teacher.py) owns the physical readout. Every cutoff here belongs to the experiment.
* [Branch search](branch_search.py) takes restoration, rollout and score callables. [The optional learner](privileged.py) uses DimOS [ResponseModel](../../dimos/autoresearch/sequence.py) and the pinned SuperMimic CPU learners. It accepts complete episodes, a differentiable reward and an optional known transition. Neither tool knows about SONIC, a wrist or a bottle. The NumPy actor can run in a simulator without importing the training library. The learning recipe and reward live in [train_teacher.py](train_teacher.py).

## Reproduce

Use the installed Sim2 packing environment, local surveyed USDZ and matching SONIC assets from [the delivery example](../g1_pickup/README.md). Run each command in its own local simulation process. Use a fresh output directory per experiment. Keep these tapes private. They contain scene and model provenance.

```bash
export DIMOS_SIMULATION=mujoco SIMULATION=mujoco DIMOS_TRANSPORT=lcm LCM_DEFAULT_URL=memq://
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1
python examples/g1_pickup/delivery.py --root "$INPUT" --assets "$PROGRAM" --case "$NOMINAL" \
    --method wrist --output "$REF" --trace --save-reference
tool=examples/g1_teacher/compare_teacher.py
python "$tool" benchmark "$REF"
python "$tool" collect "$REF" --split train.json --output data
python "$tool" collect "$REF" --split valid.json --output data
```

The benchmark requires the replayed 1,290 steps to match every position, velocity and applied actuator command, then repeats the last 605 from a restored branch. For a longer recording, add `--branch-tick N` to benchmark the entire capture and repeat from control tick N. For example, the full delivery recording starts its tote approach at tick 9421. Find the corresponding `tote_over` time in your own `stages.jsonl` and multiply by the control rate. The clocks run at 50 Hz control and 500 Hz physics. This benchmark uses wall nanoseconds because the synchronous simulator replaces the ordinary control clock.

Use the delivery split format, a JSON object mapping unique names like `train00`, `valid00`, `dev00` and `held00` to spatial overrides. Keep the two-digit suffix for excitation seeding. Use disjoint robot XY, start heading and target XY, with the other five bottles loose. Parallel workers may use disjoint `--case` lists. Generate splits before collecting. For this fixture the capture must contain the same phase timing, with lowering starting at tick 520, closing at 853, lift at 972, move at 1186, release at 1592 and withdrawal completed by 1980. A new task needs its own phase alignment and score.

Use the [carry example's SuperMimic pin and CPU patch](../g1_carry/README.md) with the declared [training environment](../g1_pickup/requirements-training.txt). Point `SUPERMIMIC` at that checkout. Training runs on CPU and requires DimOS on the import path. The inference process only needs NumPy and the simulator.

```bash
export TORCH_COMPILE_DISABLE=1
trainer=examples/g1_teacher/train_teacher.py
PYTHONPATH="$SUPERMIMIC/src:$PWD" python "$trainer" fit1 data
python "$tool" refresh "$REF" --split train.json --actor sm1=fit1/actor.npz --output refresh
PYTHONPATH="$SUPERMIMIC/src:$PWD" python "$trainer" fit2 data refresh
python "$tool" compare "$REF" --split dev.json --output dev \
    --actor sm1=fit1/actor.npz --actor sm2=fit2/actor.npz
python "$tool" grade "$REF" --output dev
```

Select on development only. Freeze the actions, reference, inputs and score before testing. In the recorded study the refreshed actor won the development comparison between learned actors. A second capture of the same approach extended through withdrawal provided the common test template.

```bash
python "$tool" place "$FULL_REF" --split held.json --output held --actor sm2=fit2/actor.npz
python "$tool" grade "$FULL_REF" --output held
```

## Interpretation

Every trial begins from standing. The shared prefix ends at tick 450. Each corrected arm can change the right wrist's horizontal offset at 10 Hz for four seconds. The command scale is 90 mm per axis, filtered at 50 Hz. The offset is held from tick 650 through the rest of the reference. The gripper command, pitch and gait remain those of the captured motion.

The simple teacher tracks the nominal wrist pivot relative to the bottle. Search uses the same feedback law with five possible target offsets. It physically simulates each through tick 1100, ranks height and two-pad support over the final half second, restores the common start and re-executes the best. Its full probe must reproduce exactly. This costs 3,250 extra control ticks per attempt. The learned actor sees the pivot error, its change, bottle tilt and displacement, elapsed phase and filtered command. It trains on eight-step response rollouts with 950 dynamics updates and 450 policy updates per round. It optimizes alignment and reduced disturbance during approach. Only the real physics test can establish lift and placement.

The independent hold score requires both pads exerting positive normal force on the bottle and the base above rim height at each of 115 control samples during movement. The placement check uses the delivery example's tote interior and requires no robot contact with the loads after withdrawal. Report both. This example does not train a retry, an insertion controller, a camera student or a six-bottle routine.

## From an empty tote to a released delivery

The [delivery experiment](run_delivery.py) takes a **complete successful reference**
from the recording command above. It needs the matching six-bottle layout, in
the order right and left Amber, right and left Chestnut, right and left Wine,
then a two-hand carry. Use a single split and distinct output directories.

```bash
for method in replay feedback search
do
    python examples/g1_teacher/run_delivery.py "$REF" --split dev.json \
        --output "$RUNS/$method" --method "$method" --budget 39
done
```

* Replay feeds the raw reference into the ordinary SONIC motor loop.
* Feedback uses a single [motion profile](delivery_motion.py) per segment. It
  tracks wrist pivots relative to the bottle, then the held base relative to
  the tote. Both wrists track the lip for the lift. The body reference drives
  the walk and set-down. The [teacher](delivery_teacher.py) supplies exact
  simulated poses. The original controller and plant run at every tick.
* Search rehearses alternative profiles with the same feedback. Each probe
  runs one segment, starting at an exact snapshot. It favors well-seated
  bottles to leave space for the next hand. It can revisit earlier choices
  when a grasp, insertion or carry fails. The budget counts segment probes.
  A partial plan continues with the first choice at each remaining stage.

All three execute once from the original reset for scoring. Search checks
SHA-256 of every position, velocity and actuator command across each selected
segment against rehearsal. The JSONL records every probe and the JSON
records the selected parameters, cost, initial digest and final score.
The NPZ holds positions at 50 Hz and solved force channels at 500 Hz
(robot on load, tote on source, tote on destination, then the four grip pads).
Use the same [delivery grade](../g1_pickup/delivery.py) as the sensor pilot.
A tilted bottle can count. A full tote still touching the robot cannot.

This is privileged trajectory optimization. It does not provide in-flight
retries on the real robot. A sensor policy must obtain its own observations,
choose actions without rehearsal and be evaluated on separate starts.

## Search pickup and placement separately

```bash
python examples/g1_teacher/run_delivery.py "$REF" --split dev.json \
    --method staged --budget 75 --output "$RUNS/staged"
```

[Staged rehearsal](staged_delivery.py) splits each of the six reaches after
pickup, 65 ticks into the move. The last stage is the two-hand lift, walk
and set-down. At the split the planner may continue the original motion,
smooth it, or use [the measured grasp](placement.py) to raise the bottle axis
and lower the base relative to the rim. It can reuse a lift for several
different placements. The physics state, grasp servo and command histories
must all agree at the split. These are experimental search choices.

The planner gets exact poses and pad contacts. It prefers both fingers on
the target at pickup and a base seated against the tote floor after insertion.
Neither preference is an additional success condition. The independent
continuous execution still starts empty and has to leave all six in the
released tote. The search journal stores one hash per attempted stage.
The result stores the action route, selected insertion parameters, actual
number of probes and number of stage digests matched on re-execution.
A complete matched route has 13 stages.

Use `--method ranked` with the same split and budget to revisit earlier
decisions by best-first search. The priority rewards bases near the floor,
upright bottles and a two-finger grip, and accounts for loose bottles
already knocked over. Trying one more alternative at a boundary costs
0.21 in these training score units. The search can return to an earlier
grasp when several recent placements failed. The execution, terminal grade
and number of available probes are unchanged. Compare the number of actual
probes and wall time as well as the final delivery count.

## Score a camera candidate

[The optical observer](delivery_vision.py) uses the calibrated torso camera,
measured G1 encoders, pelvis IMU and one active wrist RGB feed. The opening
model sees five head views. It locates six bottles and the lip. Later head
views update the rim. While the hand moves a bottle the wrist model estimates
the base relative to the grip pivot. Only the identity of the next target,
approach sequence and reference motion are given. This version assumes the
feet remain planted at the source, the support height is known, and unpicked
bottles remain near their initial locations. It uses no destination vision.

Package three ONNX models and the chosen motion profiles with the standard
DimOS candidate manifest. Packing is offline. It compiles the demonstration
into relative trajectories, timing and the original body requests. The
[candidate program](delivery_program.py) is sufficient to issue those requests
from optical and proprioceptive observations. There are no test poses, solver
samples or simulator identities in the program.

The evaluator needs the site and initial approach fixture. Here `fixture/`
only contains `reset.json` referencing the installed scene and local assets.
The example uses a fixed approach sequence for this office.

```bash
visual=examples/g1_teacher/run_camera.py
python "$visual" "$REF" camera.zip pack --revision "$(git rev-parse HEAD)" \
    --start start.onnx --rim rim.onnx --wrist wrist.onnx
mkdir -p fixture
cp "$REF/reset.json" fixture/
python "$visual" fixture camera.zip run --split dev.json --output camera-dev
```

For the smoothed insertion experiment, add `--profile 0 2 0 0 0 0 0` and
`--insertions placement.json` to the pack command. Indices begin at zero.
These parameters modify the wrist trajectory around the pivot. Distances are in metres and pitch is in degrees. Model weights are part of the candidate too.

```json
{
  "2": {"open_height_m": 0.050, "pitch_deg": 0.0},
  "3": {"open_height_m": 0.056, "pitch_deg": 5.0, "offset_m": 0.011},
  "4": {"open_height_m": 0.069, "pitch_deg": -12.0}
}
```

The example requires the two mounted Dex1 imagers and the depth-capable
head camera in the delivery scene. It feeds back measurements from those
devices in stepped simulation. The viewer or the physical robot is not
required. Each run saves its camera estimates, the same force and position
traces, score and candidate digest. Sensor support in simulation does not
establish calibration, latency or transfer on a real G1.

## Fit camera models from the simulated task

Use [render_vision.py](render_vision.py) with the simulation environment.
Give each approach a unique name. Split by approach **before** rendering.
Keep every alternate action and every exposure of a given start on one side
of that split. The held evaluation contains no training examples.

The opening model sees registered RGB and measured height. Varying the layout,
camera and stance for its synthetic training images is independent of task
execution. Later observations come from physics traces at the control rate.
Use the position archives written by `run_delivery.py`, including misses.
For example, the following commands use an existing `$REF`, disjoint start
files and the single-pass teacher. A search run also exposes poses for fitting.

```bash
export PYTHONPATH="$PWD/examples/g1_teacher:$PWD/examples/g1_pickup"
teach=examples/g1_teacher/run_delivery.py
render=examples/g1_teacher/render_vision.py
python "$render" "$REF" frames/open opening train.json --count 112 --views 8
python "$render" "$REF" frames/spread --seed 202612202 opening train.json --count 168 --views 6 --spread
python "$render" "$REF" frames/check --seed 202612203 opening valid.json --count 24 --views 3
python "$teach" "$REF" --split train.json --method feedback --output train-runs
python "$teach" "$REF" --split valid.json --method feedback --output valid-runs
python "$render" "$REF" frames/train recorded --jitter train-runs/*.npz
python "$render" "$REF" frames/valid recorded valid-runs/*.npz
```

[The training command](train_vision.py) only requires the separate
[training dependencies](../g1_pickup/requirements-training.txt). The
following recipe fits 10 opening landmarks, four rim landmarks during
manipulation, and one shared wrist model for the six bottle identities.
Change `--device mps` to `--device cpu` or `--device cuda` for another host.

```bash
fit=examples/g1_teacher/train_vision.py
python "$fit" start optics --train frames/open/*.npz frames/spread/*.npz --valid frames/check/*.npz --device mps --steps 1800 --seed 220
python "$fit" rim optics --train frames/train/*.npz --valid frames/valid/*.npz --device mps --steps 2400 --seed 321
python "$fit" wrist optics --train frames/train/wrist/*.npz --valid frames/valid/wrist/*.npz --device mps --steps 3600 --seed 221
```

Each model writes a training receipt, PyTorch weights and a CPU-checked
ONNX export. Use the three ONNX files as inputs to the pack command above.
The example learns visual measurements. Its action sequences and feedback
gains are specified separately. The wrist targets are base position in mm,
unit up vector and contact of both opposing pads with the designated object.
Even when a target is missing, a frame supervises contact. Only bilateral
grasps supervise pose. Validate contact on a set containing misses and
report complete physical outcomes separately from frame errors.

For the pump bottles, try a second wrist fit using the same files, seed
and number of updates. This optional model pairs the adjacent left and
right examples of each shape. Its training order is Amber01, Amber02,
Chestnut02, Chestnut01, Wine02, Wine01. Half of each minibatch samples
those identities equally. It estimates the centre and a unit axis and
supervises locations along that axis at the base, chamber and cap. The
export still returns the wrist-relative **base**, axis and contact logit.

```bash
python "$fit" wrist axes --paired-axes --train frames/train/wrist/*.npz \
    --valid frames/valid/wrist/*.npz --device mps --steps 3600 --seed 221
```

Keep all branches from a restored state in one split. Use the same
approach name for a group of alternatives, for example
`train004-s2a0.npz` and `train004-s2a1.npz`.

## Find the next loose bottle and the contents of the tote

The optional layout head predicts two spatial maps per bottle, one on
the table and one in the tote. A third outcome represents missing
evidence in the crop, including an airborne base. The last four maps
locate the corners of the rim. Only the projected RGB-D image goes into
the model. The six surface labels come from the same tote transform and
interior test as the delivery grade. They supervise training offline.

Recorded traces can include a reference index per pose in `ref`. This
aligns the images after a repeated action or a pause to reposition the
feet. Keep the two attempts in the same split. For example, with heading
errors of up to 0.05 radians in the reconstructed view, train from a rim
model and render the held-out approaches independently.

```bash
python "$render" "$REF" frames/layout recorded --jitter --yaw-range 0.05 train-runs/*.npz
python "$render" "$REF" frames/check-layout --seed 202612204 recorded --yaw-range 0.05 valid-runs/*.npz
python "$fit" layout optics --train frames/layout/*.npz --valid frames/check-layout/*.npz \
    --rim-weights optics/rim.pt --device mps --steps 4300 --seed 782603
```

The layout receipt includes a confusion matrix with true class in rows,
prediction in columns and order table, tote, unlocalized. Position error
covers all targets with a surface label, including classification misses.
Decode `layout.onnx` with `delivery_vision.layout`. A strong frame score
alone does not establish a successful grasp, insertion or full delivery.

## Score a reach with a pause or another attempt

A controller can supply a lazy sequence of `(reference_tick, BodyTarget)`
pairs per segment to `run_delivery.score_requests`. A held reference still
advances SONIC once and the physics ten times. To try the grasp again the
controller sends new body requests. The plant, solver and controller history
keep advancing. Only the teacher's offline rehearsal restores checkpoints.

In the resulting trace `q[i]` precedes request `ref[i]`, and the corresponding
ten solved force samples start at `forces[10*i]`. Both arrays of poses and
reference indices include an end entry. Use elapsed indices for duration,
contact and retention. Use `ref` only to locate gestures, which may repeat.

## Distill decisions from the camera controller's own attempts

The staged teacher can look ahead using exact contacts. The student gets
one forward attempt. It keeps the demonstrated order, clock and walking
reference. An affine policy chooses a reach at the start of a pickup and
an insertion at the top of a lift. The chosen controller keeps tracking
the object. A new measured wrist offset changes subsequent commands even
when the discrete choice stays the same.

For each training decision, save the measured observation **before**
trying any alternatives. Restore the plant, controller and sensor history
together for each attempt. Refresh the encoders and IMU after restore.
Evaluate each candidate through the same sensor feedback used online.
Score the resulting physical state with the teacher. Use the same group
for every branch, retry and image from a starting approach. The test
starts must stay outside the trainer.

Write one JSON line per comparison. For example, a choice between two
reaches for the fifth object might look like this.

```json
{"group":"training-001","stage":"pick","bottle":4,"observation":[0.53,-0.19,-0.09],"rewards":{"0":1.0,"1":0.0}}
```

- `group` identifies the independent starting approach. Fit with at least
  two groups per decision for leave-one-approach-out diagnostics.
- `bottle` is zero-based in the pick order. A given stage and bottle
  uses the same action menu on every row. Each value is the teacher's
  score for that alternative. Larger is better.
- `pick` uses the observed bottle base relative to the pelvis, in pelvis
  axes and metres. Action names index the reach options for that pickup.
- `place` uses the 13 numbers returned by `placement_observation` after
  acquiring the frame at `move + 65`. The first six are the bottle axis
  and base position in tote coordinates. The wrist network supplies the
  remaining seven values in its original units. The example uses `gap`
  and `lower` for the two central placements, and `gap`, `straight`, and
  `turned` for the last two. The gap controller uses the head view to
  estimate the space between neighbouring bottles. The reach and placement
  menus are task-specific. The paired score fit in `dimos.autoresearch`
  only sees arrays of observations, outcomes and group identifiers.

```bash
export PYTHONPATH="$PWD/examples/g1_teacher:$PWD/examples/g1_pickup"
example=examples/g1_teacher
python "$example/train_student.py" panels.jsonl learned.json --penalty 1 > learned-cv.json
python "$example/train_student.py" panels.jsonl fixed.json --penalty 1 --constant > fixed-cv.json
for variant in learned fixed; do
  python "$example/run_camera.py" "$REF" "$variant.zip" pack \
    --revision "$(git rev-parse HEAD)" --profile 0 2 0 0 0 3 0 \
    --start optics/start.onnx --rim optics/rim.onnx --wrist optics/wrist.onnx \
    --student "$variant.json" optics/layout.onnx --reaches reaches.json
  python "$example/run_camera.py" "$REF" "$variant.zip" run --distilled \
    --split valid.json --output "validation-$variant"
done
```

Use `--reaches` for a JSON object mapping pick indices to fitted `Reach`
parameters. Omit it for nominal pickups. A fitted approach hands its
filtered residual to the original placement reference. The candidate
contains the learned scores, action definitions, four optical networks
and compiled references. Only the trainer needs the action labels.
The example requires a calibrated table height, camera mounts, a
registered head depth image and the initial heading convention above.

The fixed comparison fits the same training panels with observations
zeroed. It retains camera servoing. Compare the full trajectories from
identical resets to isolate the effect of conditioning the decisions on
observations. The per-group returns printed by the trainer measure local
teacher preferences. Count complete deliveries separately using the
release, destination support and six-object criteria. Runtime receipts
include the actual observation, scores, action and tick for every choice.
