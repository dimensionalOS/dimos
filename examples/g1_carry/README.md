# Learn a two-hand carry on top of SONIC

This is a simulation experiment for the [packing suite](../../docs/usage/g1-packing.md).
Start from a SONIC program that actually lifts the loaded tote. The collector runs
the normal stepped pilot from standing. The experiment changes only the common
pitch of the two wrist references in carry. The controller still owns the
joints, footwork and hands. A new program starts with zero correction.

## What is learned

* SuperMimic fits a small differentiable model of the closed loop from 10 Hz
  windows. Predict six steps from a measured start. Train a tanh actor by
  backpropagating through ten model steps. This uses the upstream learners,
  with a task-specific representation, physics predictor, reward and actor.
* [Success Guided Sampling](https://arxiv.org/abs/2610.12465) chooses **imagined**
  resets by development configuration and elapsed quarter. The last 100 Boolean
  outcomes per bucket drive the paper's manipulation kernel. Success requires
  predicted horizontal tote lean below 0.14, worst bottle tilt below 0.349 rad
  and minimum pad load at least 1 N throughout the imagined second.
  These numbers belong to practice only. A second fit uses uniform sampling,
  the same model, zero initial actor, seed and compute budget.
* The actor sees four projections of gravity from the measured pelvis and
  wrists plus its previous filtered command. Object poses and solved loads
  are supervised targets and reward signals. They are unavailable to the
  exported actor. The JSON is five weights, a bias and an output scale.
  No training dependency or neural network service runs in the control loop.

## Collect with installed DimOS

Use the installed packing environment and its locked dependencies. Split **before**
collection. Reserve independent source approaches and layouts for evaluation.
Use one packing case JSON per development configuration. Keep a common gait and
sensor profile. The example uses the first 16.2 s of an 18.8 s loaded walk,
before the terminal blend. Baseline bundles must be packed against the same
source contract as the learned bundles.

```bash
python examples/g1_carry/collect.py base.zip development-a.json 0 a0.npz
python examples/g1_carry/collect.py base.zip development-a.json 5 a5.npz
```

Indices 0–4 are constant commands. Later indices add seeded 600 ms steps.
Collect multiple traces per configuration. Only use runs entering carry for
system identification. Retain all attempts for end-to-end evaluation. The
collector needs loaded examples covering all four quarters in each group.
Truncated carries contribute only available windows. A minimal manifest looks
like this, with paths relative to its directory and independent model-validation
episodes from the development set.

```json
{"train":[["a0.npz","a5.npz"],["b6.npz","b7.npz"]],"validation":["a8.npz","b9.npz"]}
```

## Train offline

Run from the checkout matching the installed wheel. The [SuperMimic source](https://github.com/HybridRobotics/supermimic)
is a training input only. Use its learner modules without the upstream GPU
simulator. The small patch postpones a type-only simulation import and selects
ordinary Adam on CPU in place of its CUDA optimizers.

```bash
work=$(mktemp -d)
git clone https://github.com/HybridRobotics/supermimic.git "$work/supermimic"
git -C "$work/supermimic" checkout 278681ec185fe031a30c63b17cd6ca0eb9102f1b
git -C "$work/supermimic" apply "$PWD/examples/g1_carry/learners-cpu.patch"
uv venv --python 3.12 "$work/venv"
uv pip install --python "$work/venv/bin/python" torch==2.11.0 tensordict==0.11.0 numpy==2.3.5 scipy==1.17.0 pydantic==2.12.5
PYTHONPATH="$work/supermimic/src:$PWD" TORCH_COMPILE_DISABLE=1 "$work/venv/bin/python" examples/g1_carry/train.py development.json fit
```

The report gives model errors against persistence in degrees (horizontal
lean error converted with the small-angle approximation, then worst bottle
angle), reset counts and the evolving sampler. Fit quality and imagined
returns do not establish closed-loop performance.

## Package and compare

Use installed DimOS again. Keep the two exported actors and an unmodified
baseline. For example, with the original program in base.json and the
repository revision in REV, package the SGS candidate as follows.

```python
import os
from pathlib import Path
from dimos.robot.unitree.g1.carry import CarryActor
from dimos.robot.unitree.g1.packing import PackingCandidate
from dimos.robot.unitree.g1.packing_artifact import pack_packing_candidate

base = PackingCandidate.model_validate_json(Path("base.json").read_bytes())
actor = CarryActor.model_validate_json(Path("fit/sgs.json").read_bytes())
candidate = base.model_copy(update={"carry_actor": actor, "name": "carry-sgs"})
pack_packing_candidate(candidate, Path("sgs.zip"), source_revision=os.environ["REV"],
                       lockfile=Path("uv.lock"))
```

Evaluate the candidates using the same installed packing pilot. Compare
against a constant pitch as well. Choose on development cases, then freeze
the comparison in the DimOS autoresearch session. Count all attempted cases
including pickup failures. Report angular RMS on paired completed carries,
loss of support, bottle tilt, delivery and the independent final grade
separately. A better carry can still yield a worse set-down.
