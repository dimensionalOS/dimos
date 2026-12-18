# Learn a single-bottle pickup over SONIC

This [packing](../../docs/usage/g1-packing.md) experiment starts the G1 at its
floor mark with five bottles in a tote and one on the table. It ends at the
transition from lifting the loose bottle to moving it. Each trial runs the
existing Sim2 packing pilot from standing. The adaptive policy requests a left wrist correction, a signed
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
Carrying ends above the receiving bench. Placement confirms release and
recounts six bottles. This G1 provider supports the surveyed pair of benches,
one loose bottle and the tote's measured pocket.

## Adaptive pickup

The v3 candidate contains a packing archive, an ONNX graph and the observation
contract. For the installed SONIC blueprint with `backend=mujoco`, `scene=packing`
and `policy=sonic`, configure `packing_bundle`, `packing_sha256` and `site_file`
on `main/g1packingskills`. Set `main/pickupworker.pickup_onnx` to the matching
graph to enable learned corrections. The dedicated worker reports the model
digest, frames and decisions through `pickup_status()`. Omitting the graph
keeps the ordinary grasp. Only left-hand pickup uses the graph on either backend.
The benchmark ends at lift. Hardware deployment remains unverified.

The actor uses one registered depth patch plus two wrist tracking samples.
Five more inputs describe path progress, available opening, shaft position,
effort and whether the gripper is closing. During closure the shaft input is the
narrowest position measured at a policy decision in that squeeze. Reopening an
empty hand would otherwise change the observation back to “close”. The minimum
resets for each descent. The recovery command can back up along the approach,
recenter before contact, or reopen after an empty squeeze. It cannot search
for a fallen bottle or initiate another pickup after a failed close.

A negative rate rewinds only the primary descent spline. Observation timestamps
and the 50 Hz controller keep advancing. Track-level refinements keep their
own timing. The filtered XY request is held during lift and blended out on
transfer. The ordinary handoff still requires measured width and effort.
The extra output layer is supervised imitation of a geometry teacher with
synthetic aim changes and jaw feedback on training histories. It is not a
grasp policy learned on hardware.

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
required in the assets. The other methods are `vision`, `proprio`, `adaptive` and `fixed`.

```bash
PYTHONPATH="$X" "$D" - "$R" "$(git -C "$X" rev-parse HEAD)" <<'PY'
from pathlib import Path
import sys
from bundle import package
root = Path(sys.argv[1])
for method in ("base", "shift", "vision", "proprio", "fixed", "adaptive"):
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
