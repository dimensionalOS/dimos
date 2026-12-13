# From a video survey to a saved action

This is a **simulation rehearsal**. The input is a 15 s, 1440 × 900 video
rendered from another simulation. Camera poses were kept out of the fit.
Object state, opposing contact and stance come from the simulator during
execution. The trial asks the G1 to lift the tote, move it 145 mm left
and put it down. Walking to a counter is a [separate check](/docs/benchmarks/robot-loop-20261213/context-actions.md).

See [operator choice](/docs/benchmarks/robot-loop-20261213/operator-choice.md)
for the later comparison that starts from a point selected in Spatial
Desktop and uses two independent sets of fresh starting states.

## Inspect the geometry

Follow the [capture and landmark guide](/dimos/experimental/scene_cooking/VIDEO.md)
for new footage. We selected 45 views at 3 Hz, registered 45 with COLMAP,
marked five manually and used the 940 mm front edge to set scale.
One far corner was ambiguous. We removed that one observation after
review. [Annotation](/docs/benchmarks/robot-loop-20261213/review.json) and [metric survey](/docs/benchmarks/robot-loop-20261213/survey.json) include
hashes for this example. The clip, full sparse model and per-trial
recordings live outside Git. Start here to reproduce from the survey.

From this directory with the G1 build installed, prepare a work directory.

```sh
export WORK="$(mktemp -d)"
python - <<'PY'
import json, os
from pathlib import Path
from dimos.experimental.scene_cooking.tabletop import fit_table

spec = json.loads(Path("table_protocol.json").read_text())["table_fixture"]
fixture = fit_table(Path("survey.json"), clear_interval_m=(-0.15, 0.06),
                    review=spec["review"])
assert fixture.model_dump(mode="json", exclude_none=True) == spec
(Path(os.environ["WORK"]) / "fixture.json").write_text(fixture.model_dump_json(indent=2))
PY
```

The measured top is 2.107 × 0.938 m at 0.729 m above the floor.
Compared with the hidden source scene, errors are 7, 2 and 9 mm.
Camera centre RMS error is 41 mm. The inferred rim measures
294 × 199 × 158 mm. The proxy uses a fixed 300 × 200 × 150 mm,
0.85 kg tote with assumed friction. Treat centimetre errors seriously.
The support, aisle and lateral sweep need review again in every new scene.

## Reproduce the comparison

The [protocol](/docs/benchmarks/robot-loop-20261213/table_protocol.json) fixes the budget, seeds, hypotheses'
scope and ranking. [Trial evidence](/docs/benchmarks/robot-loop-20261213/transfer-evidence.json) identifies
the evaluator wheel, model, sources, recordings and outcome of each trial.
It covers only revision `e64165313a`. Earlier results without an object
target were discarded. A regression now compares the live and offline
table plans.

| Candidate | Change under test | Development | Reserve |
| --- | --- | --- | --- |
| 1 | Original reference at `89c791e6bf` | 0/3 | 0/5 |
| 2 | Operator stance at `538156c0a7` | 1/3 | unused |
| 3 | [450 mm reach, 16 mm heel offset](/docs/benchmarks/robot-loop-20261213/table-3.json) | 3/3 | 3/5 |
| 4 | [Raise feedback gain from 0.70 to 0.90](/docs/benchmarks/robot-loop-20261213/table-4.json) | 0/3 | unused |

The two reserve failures for candidate 3 held the tote at misses of 36.0
and 25.9 mm against the 25 mm pre-release gate. The successes finished
14.0, 9.5 and 21.1 mm from the target with one second of stable support.
At 500 Hz those same releases show 80, 92 and 8 ms total support
interruptions during settling. No successful trial lost opposing grip
while carrying. This small, paired comparison is now public development
history. Use new cases for new blind tests.

Use two installations. `G1_PYTHON` points to Python 3.12 with the
non-editable DimOS G1 wheel, its locked dependencies and the model in
the manifest. `DIMOS_DATA_DIR` must resolve the G1 and kitchen assets.
`SESSION_DIMOS` points to the normal CLI with the generic autoresearch
owner at `da6713b255`. Keep the working directory here. The CLI
below exercises the same command evaluator and budget as the recorded
Session API run. Preserve the hashes of the evaluator, protocol and assets
with the results.

```sh
repo="$(git rev-parse --show-toplevel)"
revision="$(git rev-parse 'e64165313a^{commit}')"
asset=dimos/robot/unitree/g1/assets/small_tote.json
git -C "$repo" show "89c791e6bf:$asset" > "$WORK/baseline.json"
git -C "$repo" show "538156c0a7:$asset" > "$WORK/stance.json"
git -C "$repo" show "$revision:uv.lock" > "$WORK/environment.lock"
cp table-3.json table-4.json "$WORK/"
evaluator="'$G1_PYTHON' -m dimos.evals.autoresearch --suite surveyed_table --agent dimos.evals.agents.g1_tote"
for session in search control; do
  count=4
  if [ "$session" = control ]; then count=1; fi
  "$SESSION_DIMOS" autoresearch init "$WORK/$session" --evaluator "$evaluator" \
    --task "$(jq -r .task table_protocol.json)" --metric verified_transfer \
    --candidates "$count" --dev-trials 3 --heldout-trials 5 --timeout 260
done
i=0
for name in baseline stance table-3 table-4; do
  i=$((i + 1))
  "$G1_PYTHON" -m dimos.robot.unitree.g1.tote_artifact \
    "$WORK/$name.json" "$WORK/$name.zip" --source-revision "$revision" \
    --lockfile "$WORK/environment.lock"
  "$SESSION_DIMOS" autoresearch submit "$WORK/search" "$WORK/$name.zip" \
    --hypothesis "$(jq -r .hypothesis "$WORK/$name.json")"
  "$SESSION_DIMOS" autoresearch run "$WORK/search" "$i"
done
"$SESSION_DIMOS" autoresearch submit "$WORK/control" "$WORK/baseline.zip" \
  --hypothesis "Original centre touchdown reference"
"$SESSION_DIMOS" autoresearch freeze "$WORK/control" 1
"$SESSION_DIMOS" autoresearch freeze "$WORK/search" 3
```

## Bring a revised program back to Desktop

The same winning program, packaged for the later live controller, missed
by 43 mm. An extra alignment 35 mm above the surface still let a tilted
corner touch. A [45 mm command](/docs/benchmarks/robot-loop-20261213/table-alignment.json) left at least
14 mm of measured clearance during alignment in five more development
starts. All five finished within 7 mm. This uses a **new controller**
at `5bb3c4332d`. It has no fresh reserve score.

Use the corresponding installed G1 build and lock for both commands.
The verifier checks runtime dependencies, model and controller source.
Changing the controller requires a new bundle and new evidence.

```sh
revision="$(git rev-parse '5bb3c4332d^{commit}')"
git -C "$repo" show "$revision:uv.lock" > "$WORK/operator.lock"
python -m dimos.robot.unitree.g1.tote_artifact table-alignment.json \
  "$WORK/operator.zip" --source-revision "$revision" --lockfile "$WORK/operator.lock"
dimos --transport zenoh --viewer none --dtop run unitree-g1-sonic-wbc \
  --choice backend=mujoco --choice policy=holosoma_global_mocap \
  --choice scene=kitchen_living --choice recording=off --choice localization=truth \
  --kitchenliving.main-spawn=tote_approach \
  '--kitchenliving.tote-scale=[0.75,0.6666666666666666,0.75]' \
  --kitchenliving.table-fixture="$WORK/fixture.json" \
  --main-controlcoordinator.tote-action-bundle="$WORK/operator.zip"
```

In Spatial Desktop `9b7a97c` use **Routines → Build**. Save **Line up at
table → Pick up → Place left → Line up at table**, then a second routine
with **Place at centre** instead. Arm the simulator and run them in
sequence. Run `20261213-042659-ad99` finished both without resetting.
Measured final errors were approximately 5 and 3 mm, with 8.3 N support
after each release. The mapper used a locally built release executable.
The installed environment used the workspace's pinned dependency
overrides. This run does not establish a clean downstream install,
reliable walking, estimated perception or transfer to hardware.


## New observations of the same workspace

[The repeat survey](/docs/benchmarks/robot-loop-20261213/repeat-survey.md)
uses independently marked points, two held-out distances and a second
assessment of alignment height. It includes the exact inputs and a
500 Hz check for contact loss after opening the grippers.
