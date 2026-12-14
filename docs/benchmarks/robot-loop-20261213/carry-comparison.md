# The revised walk softened the turn but lost more deliveries

Use [the fixed protocol](/docs/benchmarks/robot-loop-20261213/carry_protocol.json) and [all 20 trials](/docs/benchmarks/robot-loop-20261213/carry-evidence.json).
Keep the existing small tote program as the default. Neither program is
qualified for deployment. Walking, holding an object and releasing it
on a surface need separate diagnosis.

## Matched apartment starts

Each column is a fixed ZIP running in the same dimOS wheel on Apple silicon,
with the Holosoma GlobalMocap checkpoint. Both were sealed before two
development cases. Both were frozen before any of the eight reserved cases.
Session history has one completed trial per start and program, including
the failures. The scene, plant and initial-state digests matched across
each pair. No interventions, falls or measured torque limit overruns.
The reserved starts are retired.

| Reserved cases 1251 to 1258 | Default | Preview |
| --- | ---: | ---: |
| Complete transfer, 50 Hz | 7/8 | 5/8 |
| Also passes the strict 500 Hz test | 4/8 | 0/8 |
| Median loaded time, seconds | 18.8 | 21.3 |
| Measured torso RMS jerk, raw / filtered, m/s³ | 171.76 / 69.34 | 128.87 / 52.00 |
| Tote RMS jerk, raw / filtered, m/s³ | 85.80 / 49.72 | 68.28 / 44.71 |
| Target torso RMS jerk, raw / filtered, m/s³ | 5.33 / 5.29 | 8.09 / 8.06 |
| Peak measured torso jerk across trials, m/s³ | 1392 | 651 |
| Planned swings matched to observed landings | 81/104 | 112/120 |
| Extra touchdowns | 30 | 1 |
| Median / p95 matched foot placement error, mm | 56.9 / 101.9 | 49.3 / 133.0 |
| Median slip distance on the worse foot, mm | 235.4 | 233.8 |
| Median longest cumulative time at an ankle limit, ms | 337 | 280 |

Median RMS values use the executed walk on all eight cases, including
failures. Only matched landings contribute to the pooled placement errors.
See [gait measurement](/dimos/evals/environments/lib/gait.py)
for timing windows, filtering, and the 6 Hz low-pass convention. Different
sampling rates or smoothing will give different jerk numbers. These are
comparative diagnostics for this simulation. The higher tail placement
error is worth investigating even though there were fewer missed swings.
No claim of a comfortable or jerk-free walk follows from the medians.

The ordinary score uses 50 Hz observations. The strict score also checks
each physics substep for unsupported flight from lift onward and rejects
pinch gaps longer than 40 ms before first support. Short bounces between
control samples explain the gap between the scores. The strict definition
still permits interruptions in table support during jaw opening while the
robot is touching the object. No passing run had uninterrupted support
from the first opening command. The per-trial file reports each gap in
milliseconds, including after 90% commanded opening.

* Default lost support in 1257. It touched the counter for 22 ms before
  the final descent on 1252. The latter was scored according to the
  declared protocol.
* Preview lost support in 1252 and 1253. It stopped before placement on
  1255 with a 28.5 mm miss against the 25 mm hover gate. No early support
  was observed on this program.
* Development 1126 and 1127 both passed with the default. Preview exhausted
  the bound on descent correction on 1126 and lost support on 1127. These
  cases did not enter the reported medians or change the selection.
* The 20 recorded evaluations sum to 1,009.1 simulated seconds and
  1,477.0 evaluator-seconds. The two arms ran concurrently, so this sum
  exceeds the elapsed time. Each evaluation ran once.

## What changed

[Preview](/docs/benchmarks/robot-loop-20261213/carry-preview.json) uses the same tracker, weights, sensor
assumptions, joint gains and physics as the default. The intervention
includes grasp orientation, wrist offsets, torso motion, foot placement,
step count and delivery compensation. These two arms cannot isolate a
cause among those changes. The next comparison should hold the grasp
and release fixed while changing the contact plan.

The first two preview ankle goals are design inputs from an offline
[MotionBricks G1 model](https://github.com/NVlabs/motionbricks/blob/54fc563aeaaf819a753d72cc9fdc6713989cdd43/docs/unitree_g1_model.md)
probe. The right and left placements use the first frame after the last
swing of each respective foot, with a threshold of 0.4 on the maximum
of heel and toe contact confidence. We rounded XY to millimetres and
heading to whole degrees. The generated wrist separation varied too
much to retain the grasp. Runtime uses fixed goals, measured initial
ankles and the existing Holosoma controller. The generator is optional,
offline and absent from the packaged controller.

## Reproduction

Use the [same two installations](/docs/benchmarks/robot-loop-20261213/README.md) with the G1 wheel, lockfile,
benchmark directory and declared assets from `e95c0dd9d6`. From this
directory use a fresh, absolute `WORK` directory and the Python API
below in the session owner's environment. `G1_PYTHON` must be the
absolute path to the wheel environment's interpreter without resolving
its Python symlink. Export `WORK`, `G1_PYTHON` and `DIMOS_DATA_DIR`
first. Retain the output from both sessions. The results are known.
These starts can be replayed as regressions only.

```python
import hashlib
import json
import os
from pathlib import Path
import subprocess

from dimos.autoresearch.command import CommandEvaluator
from dimos.autoresearch.session import Budget, Session, SessionInfo

here = Path.cwd()
work = Path(os.environ["WORK"])
python = os.environ["G1_PYTHON"]
rev = "e95c0dd9d601d18b2ab7fe5333f49b3fb532782f"
repo = here.parents[2]
assert subprocess.check_output(["git", "rev-parse", "HEAD"], text=True).strip() == rev
protocol = Path("carry_protocol.json").read_bytes()
rules = json.loads(protocol)
command = CommandEvaluator(
    argv=["/usr/bin/env", "DIMOS_DATA_DIR=" + os.environ["DIMOS_DATA_DIR"], python,
          "-m", "dimos.evals.autoresearch", "--suite", "counter_delivery",
          "--agent", "dimos.evals.agents.g1_tote"],
    cwd=here, timeout_s=260,
)
sessions = []
for name, path in (("control", repo / "dimos/robot/unitree/g1/assets/small_tote.json"),
                   ("search", here / "carry-preview.json")):
    bundle = work / (name + ".zip")
    subprocess.run([python, "-m", "dimos.robot.unitree.g1.tote_artifact", path, bundle,
                    "--source-revision", rev, "--lockfile", repo / "uv.lock"], check=True)
    session = Session.create(work / name, SessionInfo(
        task=rules["task"], metric="verified_transfer", experiment="command",
        budget=Budget(max_candidates=1, dev_trials=2, heldout_trials=8),
        settings={**command.model_dump(mode="json"), "source_base": rev,
                  "protocol_sha256": hashlib.sha256(protocol).hexdigest()},
    ))
    hypothesis = rules["baseline"] if name == "control" else json.loads(path.read_bytes())["hypothesis"]
    session.submit(bundle.name, bundle.read_bytes(), hypothesis)
    sessions.append(session)
for session in sessions:
    session.evaluate(1, "dev", command)
    session.freeze(1)
for session in sessions:
    session.evaluate(1, "heldout", command)
```

Receipts include archive manifests, matched initial state identifiers,
trial, metrics and recording hashes. Keep local recordings outside the
source tree. A new build may produce different archive digests. Check the
recorded component hashes and preserve the new receipts separately.


[The follow-up](/docs/benchmarks/robot-loop-20261213/pickup-comparison.md)
holds the current grasp fixed, then tests both pickup parameters
independently. Check that comparison before using these historical
results as a baseline for Desktop.
