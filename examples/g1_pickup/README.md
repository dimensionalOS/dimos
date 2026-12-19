# Learn a bottle pickup and evaluate delivery over SONIC

This [packing](../../docs/usage/g1-packing.md) experiment starts the G1 at its
floor mark with five bottles in a tote and one on the table. It ends at the
transition from lifting the loose bottle to moving it. Each trial runs the
existing Sim2 packing pilot from standing. The adaptive policy requests a wrist correction, a signed
descent rate and a jaw opening. The packing program locates the bottle, selects
a stance and controls the transition into lift. SONIC tracks the whole body.

The example owns training, perturbations and scoring. DimOS owns the robot
observations and commands in `dimos/robot/unitree/g1/pickup_{observation,policy}.py`.
The same policy runs in the stepped pilot and, optionally, in the surveyed
room and [SONIC bottle configuration](../../docs/usage/g1-packing.md#bottle-to-tote-on-the-normal-sonic-blueprint). The generic DimOS learning and candidate interfaces are unchanged.
The pilot and audit APIs are internal. Use a matching DimOS revision and wheel.

## Try a frozen candidate

Follow the packing guide for Python 3.12, an installed wheel with the Sim2 and
G1 dependencies, and the SONIC model assets. Run the scripts from outside the
source tree with absolute paths so imports use the wheel. The commands below
use `X` for this example directory, `D` for the installed Python interpreter
and `R` for an experiment directory. The private China Office case and weights
are kept outside git.

```bash
"$D" "$X/pickup.py" "$R" fresh06 "$R/chosen/vision.zip" "$R/before.npz"
"$D" "$X/pickup.py" "$R" fresh06 "$R/chosen/adaptive.zip" "$R/after.npz"
```

Each invocation prints an independent score and records the same raw streams.
The primary outcome requires reaching the end of lift and maintaining all of
the following over the final 250 physics solves (500 ms).

* Bottle base at least 120 mm above the source and tilt at most 20 degrees.
* Both pads of one hand each supply at least 1 N. Other robot support stays
  below 1 N and source support below 0.5 N. The bottle remains outside the tote.

Count all attempts, including registration and approach failures. Report
paired wins, paired losses and a two-sided exact sign test on discordant pairs.
Report maximum horizontal bottle displacement during descent separately among
episodes entering that phase. Keep evaluation criteria out of the controller.

## Use the skills in simulation

On the packing blueprint, `ContextualSkills` exposes `pick(target, revision)`,
`carry(target, revision)` and `place(target, revision)`. Read the available
targets and current revision from `list_actions()`. Each call returns a run ID.
Check its receipt and refresh the revision before issuing another command.
The same skills work with other DimOS action providers that offer these verbs.

For a saved routine, let `skills` be the `ContextualSkills` RPC handle. The
provider supplies the tote and worktop IDs for this site.

```python
context = skills.interaction_state()["context"]
tote = next(o["target"] for o in context["offers"] if o["verb"] == "load")
bench = next(o["target"] for o in context["offers"] if o["verb"] == "deliver")
steps = [
    {"verb": "pick", "target": "bottle"},
    {"verb": "place", "target": tote},
    {"verb": "pick", "target": tote},
    {"verb": "carry", "target": bench},
    {"verb": "place", "target": bench},
]
routine = skills.save_routine("Stock and transfer", steps)
run_id = skills.run_routine(routine["id"], context["revision"])
```

With a preloaded tote, save just `steps[2:]`. The original `load` and `deliver`
shortcuts still run the same motions continuously. Separate steps keep the
grasp active and monitor the jaws while waiting. A pick receipt records the
lift and measured grip. Check `context.possession` for current evidence.
Carrying ends above the receiving bench. Placement confirms release. With
[learned perception](#train-head-camera-perception-for-an-empty-tote) the
provider reports the estimated contents. To choose another bottle after
each release while the provider still reports `ready`, use the five steps
above with this call in place of `save_routine`.

```python
routine = skills.save_routine(
    "Load and deliver", steps, repeat={"through": 2, "while_state": "ready"}
)
```

The example targets two surveyed benches and six pockets. For a fixed
sequence, `station.py --delivery --wrist --bottles 6` produces 15 steps.
The count specifies how many transfers to request. It does not move props.
A geometric candidate retains its original inventory checks.

## Evaluate a complete delivery

`delivery.py` runs the contextual actions in stepped Sim2. It creates a new
controller and rechecks the visible inventory before each reach. With
learned perception, the reset count sets the experiment's time budget.
The observed load determines whether to request another pickup. With a
geometric candidate the reset count also sets the number of transfers.
The controller receives no reset poses,
contact forces or simulator object IDs. In the office fixture the final bottle
starts outside. Additional loose bottles may be staged in
`additional_loose_xy_m`, keyed by the corresponding load prim.

```sh
"$D" "$X/delivery.py" --root "$R" --assets "$R/input" --case office \
  --method wrist --output "$R/results/wrist/office" --trace
```

Pair this with `--method adaptive` in a separate output directory. Both use
the same `base.zip` and `adaptive.onnx`. Only the wrist arm consumes
`wrist.onnx`. Compare a fixed list of fresh poses in `input/split.json`.
Mid-descent perturbations in `input/nudge.json` have their own results.

`result.json` separates receipts, final state and the original audit. Delivery
requires receiving-table support, six bases below the rim inside the tote,
and zero final robot contact. The report includes continuous duration.
`audit.json` retains the stricter gait, contact and fixed-point assessment.
Its initial inventory and first-lift channels assume five packed and one
loose. For multiple pickups inspect every receipt and the final outcome.
`decisions.json` records policy commands. `--trace` adds recorded poses
and contact channels for replay. The scripts keep all scores in the experiment.

### Learn an approach and reach from development runs

Run the wrist command above on development starts with an empty tote. Save
each case in a separate directory. Keep every reset of the same approach
together when separating training and evaluation. Use both arms and include
examples with and without a step, missed grasps, and releases to both rows
and columns. The fitter needs observations for each of those choices.

```sh
cat "$R"/results/development/*/reach.jsonl > "$R/development.jsonl"
"$D" "$X/train_reach.py" "$R/development.jsonl" "$R/input/program.json" "$R/learned.json"
```

In the candidate's own input directory use the resulting file as
`program.json`. Package it with the same installed runtime, lockfile, site
and wrist models used for evaluation. Pass the resulting candidate as
`--bundle` to `delivery.py`. For example, with `I` pointing to those inputs,
`SCENE` to the staged office USD and `REV` to the installed source revision,

```sh
"$D" "$X/station.py" "$I" "$R/learned" --revision "$REV" --lockfile uv.lock \
  --scene "$SCENE" --bottles 6 --wrist --delivery
"$D" "$X/delivery.py" --root "$R" --assets "$I" --case "$CASE" --method wrist \
  --bundle "$R/learned/candidate.zip" --output "$R/results/learned/$CASE" --trace
```

The trainer uses the shared affine fitter in `dimos.autoresearch.regression`.
The G1 example owns features and labels. It fits two scores for a direct
reach and an extra approach, a pinch correction from the measured wrist
relative to the bottle, a lateral arc for clearing the pump, and a release
offset per pocket class. `lifted` means the program entered the transfer
phase. These are observational examples. Harder starts can be more likely
to need steps. Compare frozen programs on the same fresh starts to measure
the net effect.

The only new runtime input is the optional `reach_actor` in the candidate.
The actor sees the surveyed camera measurements and body feedback already
available to the skill. The trace exporter uses simulated object poses and
root pose **after** a rollout to label grasp and placement error. Keep these
out of the policy. Score inventory receipts, physical retention and empty
start delivery separately. An isolated lift or a preloaded carry cannot
establish end-to-end success.

## Adaptive pickup

The v4 adaptive candidate contains a packing archive, `adaptive.onnx` and the
observation contract. The wrist variant adds `wrist.onnx`. Rebuild the inner
packing archive against the installed policy sources before packaging either
variant. For the installed SONIC blueprint with `backend=mujoco`, `scene=packing`
and `policy=sonic`, configure `packing_bundle`, `packing_sha256` and `site_file`
on `main/g1packingskills`. Set `main/pickupworker.pickup_onnx` to the matching
graph to enable learned corrections. The dedicated worker reports the model
digest, frames and decisions through `pickup_status()`. Omitting the graph
keeps the ordinary grasp. The active hand selects its own camera, forward kinematics and shaft measurements.
The benchmark ends at lift. Hardware deployment remains unverified.

The actor uses one registered depth patch plus two wrist tracking samples.
Five more inputs describe path progress, available opening, shaft position,
effort and whether the gripper is closing. During closure the shaft input is the
narrowest position measured at a policy decision in that squeeze. Reopening an
empty hand would otherwise change the observation back to “close”. The minimum
resets for each descent. The recovery command can back up along the approach,
recenter before contact, or reopen after an empty squeeze. With
`retry_empty_close` enabled in the packing program, the skill can withdraw,
take a new inventory and attempt one more reach.

A negative rate rewinds only the primary descent spline. Observation timestamps
and the 50 Hz controller keep advancing. Track-level refinements keep their
own timing. The filtered XY request is held during lift and blended out on
transfer. The ordinary handoff still requires measured width and effort.
The extra output layer is supervised imitation of a geometry teacher with
synthetic aim changes and jaw feedback on training histories. It is not a
grasp policy learned on hardware.

## Wrist RGB alignment

Set `main/pickupworker.wrist_onnx` alongside `pickup_onnx` to enable the wrist
variant in the surveyed simulation. The dedicated worker subscribes to the
same `main/left_wrist_image` and `main/right_wrist_image` as the recorder. Each wrist observation is an RGB
image of the opposing fingers and bottle. A small convolutional network takes
an 80 × 60 area resize plus measured wrist roll and pitch. It estimates the
horizontal displacement from the pinch point to the bottle chamber in the
hand's yaw frame. The runtime rotates this estimate into odometry axes for
alignment during descent and placement. Head depth still drives the adaptive
grasp. The single-pickup benchmark stops before placement.

Both stepped variants configure the same head and wrist cameras and render the same views. Changing the
Filament viewport layout can alter head-depth rounding and subsequent commands.
Only the wrist variant consumes the extra pixels. Use the same revision and
approaches for the comparison. The simulated lens pose comes from the CAD
aperture, with nominal intrinsics and image roll. Physical hand-eye calibration,
exposure timing and grasp visibility still need measurements.

To inspect an archived trace, restore the matching scene and joint order.
`wrist_render.py` runs forward kinematics on recorded `qpos` without advancing
physics. It saves full RGB and the chamber and pump projections at 5 Hz. The
projections include hidden and off-screen points. A pickup trace contains
`lower` and `close`. A full delivery trace can also contain `set`.

```bash
"$D" "$X/wrist_render.py" "$R" "$R/runs/practice24.npz" "$R/views.npz"
```

For a new stepped collection, add `--record-wrist` to `pickup.py`.
`wrist_frame` contains 50 Hz tick indices into the pose, reference, phase and
jaw arrays. `wrist_progress` holds the corresponding policy request's path
fraction and is NaN outside requests. All fields with simulator poses, object
coordinates or projections belong to the training trace.

## What runs where

* `pickup.py` samples the native 640 × 480 head depth at 5 Hz. `pickup_observation.py`
  uses the camera transform, estimated torso pose, measured wrist FK and the
  registered table height. Each 64 × 64 cell grid covers 160 mm around the
  measured pinch. The second input holds two samples of tracking error,
  orientation, height and previous requests. The actor sees no solver state,
  object transform, segmentation, commanded start offset or contact impulse.
* `bundle.py` defines the archive and model contract. The exported ONNX runs
  on CPU. It requests XY displacement in centimeters during descent. `servo.py`
  converts it into the existing measured wrist correction at 50 Hz, filtering
  at gain 0.2 and retaining the last request through closure and lift.
* `windows.py` extracts independent sequences from Sim2 logs for training.
  Training uses the known nominal table plane, solver poses and jaw gap.
  The geometry teacher targets a pinch 93 mm up the bottle with a 7 mm
  fore-aft offset for this grip. There is no human demonstration dataset.
* `visual_mimic.py` uses [SuperVisualMimic](https://github.com/SuperVisualMimic/SuperVisualMimic/tree/6db2a228973fe1f2b6962bb3fbda704062ad55df)
  `DepthEncoder` and `MultiEncoderAE`. Privileged and sensor encoders share a
  decoder and align their latents. Only the sensor branch ships in the actor.
* `contact.py` uses [Dexify](https://github.com/sanbens/dexify/tree/56e114d108f305c1be4337afb615b17f02cf9167)
  signed-distance queries on the actual bottle collider union. `dynamics.py`
  uses six pad probes and a palm probe. A learned model of the closed loop
  predicts wrist and object motion. `train.py` first imitates the teacher
  and then differentiates through three 200 ms steps, penalizing misalignment,
  premature movement, tilt and abrupt requests. Imagined observations translate
  the recorded depth patch with gradients stopped. Stepped evaluation renders
  fresh camera frames at every sample. This adaptation omits Dexify's human
  retargeting and critic and SuperVisualMimic's terrain environment.
* The matched `proprio` actor is trained and evaluated with the new depth patch
  zeroed. All arms retain the standard initial inventory and survey. `fixed`
  requests a single development-set correction. These two controls distinguish
  reactive vision from learning a bias.

## Reproduce the training runs

The study handoff contains `windows/*.npz` (one file per usable sequence) and
`input/field.pt`. Those are sufficient to train. Use a separate CPU environment.
The pinned upstream trees are imported directly, without patching them.

```bash
T="$(mktemp -d)"
git clone --filter=blob:none --sparse https://github.com/SuperVisualMimic/SuperVisualMimic.git "$T/svm"
git -C "$T/svm" sparse-checkout set src/supervisualmimic
git -C "$T/svm" checkout --detach 6db2a228973fe1f2b6962bb3fbda704062ad55df
git clone --filter=blob:none --sparse https://github.com/sanbens/dexify.git "$T/dexify"
git -C "$T/dexify" sparse-checkout set dexify/{core,data,mdp,algo,models,robots}
git -C "$T/dexify" checkout --detach 56e114d108f305c1be4337afb615b17f02cf9167
uv venv --python 3.12 "$T/venv"
L="$T/venv/bin/python"
uv pip install --python "$L" -r "$X/requirements-training.txt"
learn_pickup() {
    PYTHONPATH="$T/svm/src:$T/dexify:$X:$X/../.." TORCH_COMPILE_DISABLE=1 \
    OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 VECLIB_MAXIMUM_THREADS=1 "$L" "$@"
}
learn_pickup "$X/train.py" "$R" "$R/first" --initial --world 320 --warm 350 --updates 105
learn_pickup "$X/train.py" "$R" "$R/second" --world 600 --warm 560 --updates 190
learn_pickup "$X/train_grasp.py" "$R" "$R/second/vision.onnx" "$R/second/adaptive.onnx"
```

Each fit writes `vision.onnx`, `proprio.onnx`, the learned dynamics and a fit
report with the exact episode IDs. Windows never cross a reset. Keep all test
traces separate. Compare the two visual candidates on the check split before
opening the test split and freeze the winner with its paired ablations.

### Fit the wrist model

Use the installed simulation environment `D` for rendering and the training
environment `L` for fitting. Supply at least three distinct development
trajectories that reached descent. Order them before rendering. The final two
source trajectories are validation examples. Keep all evaluation cases out
of these files. Each augmentation shifts the loose bottle by up to 27 mm per
horizontal axis in a recorded pose. These static views supervise alignment.
Only fresh stepped trials measure contact and pickup outcomes.

```bash
"$D" "$X/wrist_examples.py" "$R" "$R/wrist-data.npz" "$R"/runs/practice*.npz --repeats 4
"$L" "$X/train_wrist.py" "$R/wrist-data.npz" "$R/second/wrist.onnx" --steps 1250 --seed 1453
```

`wrist.json` reports per-axis validation errors in millimetres using the
exported ONNX graph and a control with shuffled images. Package the result
beside the same `adaptive.onnx` used for the head-only comparison.

### Train and compare both hands on complete delivery traces

A delivery manifest names the archive and the chamber geometry for each
descent in order, including retries. Use the actual target from that trial.
The actor never receives the prim name. The adjacent `decisions.json` records
the active hand. Both wrist transforms and the chamber position come from
the same recorded pose. The collector stores 80 × 60 RGB, attitude, labels
and per-frame provenance. For example, a two-pick training run and a
different reserved one-pick run can use this manifest.

```json
[
  {"path":"train/trajectory.npz","split":"train","targets":["/world/Handling/Amber01/ChamberX","/world/Handling/Amber02/ChamberX"]},
  {"path":"held/trajectory.npz","split":"test","targets":["/world/Handling/Amber02/ChamberX"]}
]
```

```bash
"$D" "$X/wrist_delivery.py" "$R" manifest.json frames.npz --repeats 5
"$L" "$X/train_wrist.py" frames.npz wrist.onnx --steps 1950 --seed 1453
"$D" "$X/score_wrist.py" frames.npz comparison.json baseline.onnx wrist.onnx
```

A `null` target skips a reach excluded from the training set. For training
variants, `"variant":"/world/Handling/Chestnut02/Barrel"` swaps the two free
body poses before rendering. `perturb_m` sets the per-axis range of extra
descent views. Keep every variant on the same side of the split as its source.
A `test` trajectory always uses the recorded poses. A separate `probe` split
can exercise synthetic variations on reserved poses. Report that comparison
separately. Training uses only `train` sources.

The `in_frame` label records whether either the chamber or plunger centre
projects into the image. An intervening object can still obscure it.
`score_wrist.py` runs the shipped inference path and reports Euclidean errors
in millimetres by hand, phase and trajectory. Close is a diagnostic only.
The current controller uses wrist alignment during descent and insertion.
Measure contact and delivery in new stepped trials.

### Continuous visual manipulation

Use a separate list of development episodes for training. Run `delivery.py`
with `--method wrist --trace` to collect each one. The trace contains the
observed inventory, requested wrist targets, measured poses, post-IK SONIC
inputs, phase boundaries and solver labels. Put one episode directory per
line in `train.txt`. A parent and its episode name together identify a trace.
Reserve new complete starts before training and exclude them from this list.
Use the same scene revision, mounted cameras and kinematic configuration.

```bash
"$D" "$X/render_motion.py" "$R" train.txt "$R/frames"
"$D" "$X/motion_teacher.py" train.txt "$R/frames" "$R/input/office.json" "$R/dynamics"
learn_pickup "$X/train_motion.py" "$R/dynamics" "$R/student" --steps 2400 --seed 7611
```

The example owns the robot, teacher, units, observations and losses.
`dimos.autoresearch.sequence` provides consecutive windows, differentiable
filtering and a learned response model for arbitrary states and actions.
The optional training environment above uses the original SuperVisualMimic
`MultiEncoderAE` and `DepthEncoder` from the pinned source. A privileged
encoder sees grasp geometry and a second encoder sees the active wrist's
intensity image. They share a decoder, with latent alignment into vision.
The supervised targets use the achieved grasp, bottle axis, insertion error
at the first rim crossing and release height. These labels include future
samples. They are confined to the trainer.

The first half of the fit imitates these targets through the reference filter.
The second half also backpropagates through a three-step model of pinch,
bottle and tilt changes. The model learns from actual SONIC upper-body inputs
and measured jaw gaps. It estimates the effect of wrist and waist changes
around the logged sequence. It treats post-IK changes as locally additive,
keeps images fixed during optimization and learns jaw commands by imitation.
This is a task adaptation. It uses neither the upstream terrain environment
nor a pretrained locomotion policy from SuperVisualMimic.

Copy `motion.onnx` next to `wrist.onnx` and `adaptive.onnx`. Set
`visual_motion` in the candidate JSON to an object containing the model
`sha256` and the selected scalar `gain`, then package the candidate with the
installed controller and lockfile. `station.py` binds all three models to
the existing pickup worker. The motion model takes a 30×40 grayscale wrist
frame and three 25-value contexts at 5 Hz. Its seven outputs adjust the
wrist position, roll and pitch about the finger pivot, waist pitch and jaw
opening. The controller filters the changes at 50 Hz from approach through
withdrawal. The existing grip servo still closes and lifts. SONIC retains
locomotion and whole-body tracking. The tote carry routine is unchanged.

Evaluate with `delivery.py --method wrist --trace` on the reserved starts,
with and without the selected motion model. `continuous.npz` separates
camera samples and predictions from filtered commands and actual reference
changes on the control clock. `empty_start_delivered` requires zero packed
initially, all six bases inside the tote at the end, receiver support and
no robot contact. Report actual arrivals independently of camera receipts,
intermediate contact or a high loading count.

### Learn a wrist correction for crowded approaches

Use the installed simulation environment for labeling and the pinned training
environment for fitting. The labeler reads a list of stepped development runs
from this same robot, scene and body order. Record them with the continuous
actor enabled and `--trace`. Use named starts with `robot_error_m`. Each needs `result.json`, `stages.jsonl`,
`trajectory.npz` and `continuous.npz`. Use a new directory for the labels.

```bash
"$D" "$X/clearance_teacher.py" "$R/office.mjb" "$R/input/office.json" \
  train.txt "$R/clearance" --compile
learn_pickup "$X/train_clearance.py" "$R/clearance" "$R/student/paired.pt" \
  "$R/corrections" --steps 3000 --seed 9217
```

`--compile` writes the MuJoCo binary for the scene. Omit it to reuse that
binary with the matching MuJoCo version. For this station the two deepest
sources in the initial layout form the training subset. A classifier learns
to select that subset from the requested source and destination relative to
the robot, plus the active hand. There is no inventory or object ID input.

The teacher reconstructs the pad locations and computes signed distances
to collision geometries on other bottles, tote walls, ribs and handles.
It previews the sweep through two camera intervals. The held bottle is
excluded until the clear phase. A local distance gradient trades finger
clearance against grasp centering and insertion alignment. The clearance
loss uses one spatial correction unit as a training margin. It imposes no
runtime limit. The teacher holds other bodies fixed at each measured pose.
Contact dynamics and command tracking still require a new rollout.

The trainer groups repeat starts by XY, balances the hands and reuses
the paired visual encoders and sequence filter. It freezes the original
`paired.pt` and exports the base and the learned correction in one graph.
Use this recipe with the original 0.5 motion gain. Evaluate
`motion-0.5.onnx` and `motion-1.0.onnx` on development starts before
freezing one as `motion.onnx` with its new digest. The two filenames give
the multiplier on the correction only. Keep the delivery test separate.
Report the learned selection errors, measured losses and final supported,
hands-off deliveries. All privileged data stays in the labeling and
evaluation processes.

### Train recovery through insertion and withdrawal

Keep one line per development rollout in `release.txt`. Use the same stepped
traces and compiled model as the clearance example, including `initial.npy`
and `reset.json`. Include successful and failed placements from both hands.
Use the active program's visual motion gain when converting measured errors
into policy units.

```bash
"$D" "$X/release_teacher.py" release.txt "$R/release" \
  --model "$R/office.mjb" --gain 0.5
learn_pickup "$X/train_release.py" "$R/release" "$R/prior/motion.onnx" \
  "$R/recovery" --steps 3600 --seed 33891
```

The example keeps each reset in one split and deduplicates recorded motions.
Each complete upright attempt runs from the move above the pocket through
hand withdrawal. A bottle that settles inside after a brush with the rim
gets zero correction. For a miss, the teacher aligns the recorded trajectory
with retained placements by the same hand in the closest pocket. It uses
the bottle's base and tilt while held, then wrist displacement and measured
finger travel as the hand opens and leaves. This is retrospective imitation.
The proposed corrections still need to demonstrate a recovery in physics.
Side pickups have their own skill and provide no upright camera sequence.

The trainer uses DimOS sequence windows and the paired visual encoders above.
Only the camera branch and measured history are added to the frozen ONNX graph.
Pickup, torso and carry commands stay with the prior. Choose the correction
multiplier on development data, pin the selected graph as `motion.onnx`, and
update `visual_motion.sha256` before packing the candidate. Verify the archived
requests against each arm's model. Evaluate from empty on fresh paired starts
and count instances of the same bottle recovered after loss separately from
cases where it never left the tote.

### Aggregate student visits

An episode from `delivery.py --trace` includes the actor's actual camera crop,
history, capture tick and requested action in `continuous.npz`. Use a folder
of these episode directories for a new collection. Keep the demonstrator
fixed when changing the student. The example uses its original motion ONNX
for ordinary commands and a privileged pinch-height correction when clearing
or retracting. Test changes to this rule through the same skill and controller
before scaling to more episodes. The measured action and the target stay
separate in each file.

```bash
"$D" "$X/motion_relabel.py" "$R/dynamics" "$R/seed" "$R/frozen/motion.onnx"
learn_pickup "$X/train_motion.py" "$R/seed" "$R/first" --steps 10000 --decay-steps 2400
# Collect full development trials using first/motion.onnx into visits.
"$D" "$X/motion_relabel.py" "$R/visits" "$R/round2" "$R/frozen/motion.onnx" --office "$R/input/office.json"
learn_pickup "$X/train_motion.py" "$R/seed" "$R/second" --append "$R/round2" --resume "$R/first" --steps 25000
```

The step count includes earlier rounds. Repeat every previous `--append`
and add the next directory. Episode names must be distinct across collections.
Continuations preserve the optimizer, sampler, response model and observation
statistics. The optional boolean `window_start` array selects eligible starting
rows for matched sampling. The trainer still checks continuity within each
attempt. An episode without a wrist query remains in the outcome denominator
and supplies no examples. A fixed collector uses the same procedure with the
original actor collecting every round. A DAgger collector uses the latest
student. Both query the original teacher, including on missed grasps.

## Collect another study

Prepare a directory `R` containing the following files under `input/`.

* `office.json` is a single packing environment configuration including station,
  bodies, USD and survey paths. `base.zip` is a normal frozen SONIC packing
  candidate using the left hand and the same Dex1 geometry.
* `split.json` maps IDs such as `practice24`, `check00` and `test03` to environment
  overrides. Use `robot_error_m`, `start_yaw_error_rad` and `loose_xy_m`. Choose
  cases and reserve held-out IDs before collecting. Optional `nudge.json` holds
  separate `nudgeNN` cases with `dv` in m/s applied to the free bottle along
  world Y at tick 180. Verify that inventory precedes the disturbance.
* `head.json` contains `head.origin_m` and `head.rotation_xyzw` from the torso
  mount and `intrinsics` with `fx`, `fy`, `cx` and `cy` from the optical camera.
  `fixed.json` contains the two fixed offsets in meters, computed on practice
  only. Average the first five teacher requests per baseline episode, then
  take the componentwise median.

Use the same compiled MuJoCo model as the collector for the following commands.
The body argument must match `bodies.loose` in the environment. The study's
bottle is a union of cylinders and boxes. Materialize one base trace per
practice/check ID and additional exploratory traces with `method="shift"` on
practice 24–55. Write these as `practiceNN.npz`, `checkNN.npz` and `shiftNN.npz`.
Collect `roundNN.npz` on practice IDs with the first visual candidate. Run
`windows.py` again on the new files before fitting the second pair.

```bash
learn_pickup "$X/contact.py" "$MODEL" /world/Handling/Amber02 "$R/input/field.pt"
"$D" "$X/windows.py" "$R" "$MODEL" "$R"/runs/*.npz
```

To create a candidate use the installed environment with `X` on the module
path. For the untrained `base` and `shift` collectors only `base.zip` is
required in the assets. The other methods are `vision`, `proprio`, `adaptive`,
`wrist` and `fixed`. Select the fitted methods you want to package.

```bash
PYTHONPATH="$X" "$D" - "$R" "$(git -C "$X" rev-parse HEAD)" <<'PY'
from pathlib import Path
import sys
from bundle import package
root = Path(sys.argv[1])
for method in ("base", "shift", "vision", "proprio", "fixed", "adaptive", "wrist"):
    package(root, root / "second", method, root / f"{method}.zip", sys.argv[2])
PY
"$D" "$X/pickup.py" "$R" practice24 "$R/shift.zip" "$R/runs/shift24.npz"
```

To apply an impulse after the first lower command, include `dv` (m/s along
world Y) and `during_lower` (control ticks) in an environment row. The physics
harness alone reads these. A model comparison with this perturbation tests
correction during descent. Use separate post-contact trials to assess recovery.
The stepped actor gets a fresh synthetic depth image every tenth tick. The live
subscriber uses acquisition time. The stepped experiment does not test camera
dropouts, network delay, the Desktop/WebXR inputs or hardware timing.

## Train head-camera perception for an empty tote

The shared [surface model](../../dimos/perception/localize/scene_centers.py)
pools registered RGB-D returns on or above the observed support plane. This
keeps the floor below a table out of its edge cells. Each column holds peak
and mean height, log return density and mean RGB. The ONNX model predicts a
class and center offset per grid cell, plus optional object attributes. Its
metadata gives the grid spacing and output stride. The shared decoder has no
robot, class vocabulary or expected object count.

Here the example labels each bottle base as loose or contained in tote
coordinates. Its five attributes describe body width, the face angle as
cosine and sine of four times yaw, and the two components of the offset to
the middle of the pump paddle. Width is in centimetres relative to 6 cm.
Offsets are in centimetres. The simulator supplies poses and mesh dimensions
only to the renderer, training targets and independent evaluation. At run
time the G1 uses aligned head RGB-D, camera registration and the measured
support plane. Geometric rim tracking, pocket selection and wrist motion
remain separate. A bottle pick needs a visible target. A tote pick can be
requested independently with free hands.

The optional scene head learns whether the load is complete from pooled
class evidence across the surface. The label uses every bottle base in the
simulated scene, including bottles outside the camera view. At inference
the model has only the image features, so it can still miss a hidden bottle.
The exported graph returns both the center field and a scene logit in one
pass. After a successful release the example averages logits across the
registered views and reports the observed state. The model score determines whether
the learned routine advances. The count shown at release includes distinct
centers observed across the current group of registered views.

For placement, the provider aligns detections in the moving tote frame. It
associates each center at most once per exposure and assigns visible centers
to distinct slots. The view before the last pickup helps rank gaps when a
neighbor disappears. Across a stance change the planner prefers a loose
target seen again on the source bench. Only current detections supply
grasp coordinates. Previously observed objects that remain visible use
their newest positions when ranking gaps.
After a miss, the existing retry withdraws and observes the worktop again.
The experiment records shaft position, effort and the measured insertion
target alongside each wrist decision in `decisions.json`.

With a scene model, `--delivery` uses a version 3 contextual routine. After
the pick and place pair, `ready` repeats the pair and `loaded` advances to
tote pickup, carry and placement. A failed action still ends the routine.
Use `--bottles N` to request a fixed sequence instead. A centers-only
network uses its observed loose and packed classes without the scene head.

Use the installed Sim2 interpreter `D` for rendering. Use an environment
`T` with the matching DimOS wheel and [training requirements](requirements-training.txt)
for fitting and validation. Split approaches before rendering. In this example
each trace is under a split, method and case directory. Record traces with
`delivery.py` and the same scene configuration. Reserve entirely separate
starts for the final paired evaluation.

```bash
"$D" "$X/render_scene.py" "$R/input/office.json" "$R/train" \
  "$R"/development/*/*/trajectory.npz
"$D" "$X/render_scene.py" "$R/input/office.json" "$R/draws" \
  "$R"/development/*/*/trajectory.npz --arrangements 1000 --seed 65391
"$D" "$X/render_scene.py" "$R/input/office.json" "$R/val" \
  "$R"/validation/*/*/trajectory.npz
"$T" "$X/train_scene.py" "$R/train" "$R/fit" --pattern '*.npz' \
  --additional "$R/draws" --steps 10500 --batch 32 --seed 3249 --device cpu --background 0.35
"$T" "$X/validate_scene.py" "$R/val" "$R/fit/scene-10500.onnx" --pattern '*.npz'
"$D" "$X/render_scene.py" "$R/input/office.json" "$R/check-load" \
  "$R"/validation/*/*/trajectory.npz --arrangements 240 --seed 920424
"$T" "$X/train_inventory.py" "$R/fit/scene-10500.onnx" "$R/fit/scene.onnx" \
  --validation "$R/check-load"
```

The additional views reuse recorded camera poses with pose jitter. MuJoCo
settles randomized partial and full loads for 0.6 seconds before rendering.
The example uses a six-bottle layout. Validation matches centers one to one
within each class and reports matches below 25 mm in XY. This tolerance is
only for the offline localization metric. A delivery is scored independently
from object poses, destination support and release.

In a **copy** of an existing station input directory `I`, bind the chosen
model to the program. Keep the existing motion and wrist actors unchanged.

```bash
"$D" - "$I" "$R/fit/scene.onnx" <<'PY'
from pathlib import Path
import shutil
import sys
from dimos.autoresearch.artifact import digest
from dimos.robot.unitree.g1.packing import PackingCandidate

directory, network = map(Path, sys.argv[1:])
model = directory / "scene.onnx"
shutil.copyfile(network, model)
program = directory / "program.json"
candidate = PackingCandidate.model_validate_json(program.read_bytes())
candidate = candidate.model_copy(update={"perception_sha256": digest(model)})
program.write_text(candidate.model_dump_json(indent=2))
PY
"$D" "$X/station.py" "$I" "$R/learned" --revision "$REVISION" \
  --lockfile "$LOCK" --scene "$USD" --delivery --wrist
```

Use the revision and lockfile of the installed wheel and the surveyed scene
USD. The sensor reads `scene.onnx` next to `site.json`. The stepped pilot
reads it next to the packed candidate. Both verify its digest. Programs
without a perception selection continue to request the original geometric
detector. Archive the program, all four networks, site and survey, training
manifest and split together. Keep the recordings and weights out of git.
