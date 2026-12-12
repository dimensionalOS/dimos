# DEC-188 simulation checkpoint, December 12

**The complete goal is not met.** The existing session/evaluation path runs on G1 and xArm, but there is no qualified G1 tote teacher or accepted G1 improvement. The fixed-arm program also fails half of its cases. This checkpoint preserves the implementation, failed experiments and exact limits of the evidence.

## Eight acceptance gates

| Gate | Verified evidence | Unfinished |
| --- | --- | --- |
| 1. Existing owners | Team Session/CommandEvaluator, EvalRunner, coordinator/Dex driver, raw arm bridge and recording/dataprep reused | Agent/orchestrator tote routine; integration of the owner branches into one normal installation |
| 2. Candidate contract | Payload/model/lock integrity, exact semantic contract, dependency/VCS checks and preflight rejection; 41 artifact/session/command/module tests | Full installed eval/scene and native-runtime qualification; loader packages install from pinned VCS, while editable checkout overrides are rejected |
| 3. Credible teacher | An old seed-20 diagnostic completes the counter transfer; official retargeter runs; unloaded source motion tracks through dense, three-point and five-point modes | Actual G1/Dex/tote interaction retargeting and loaded coordinated walking; perception |
| 4. Measured improvement | Frozen six-candidate budget, three development cases and five reserved cases; physical/gait gates and all 23 results retained | All 18 development scores are zero; candidate 6 scores 0/5 held-out; no accepted improvement |
| 5. Learning path | Actual model weights bundled and executed; completed trace exported through normal dataprep to 5,675 samples at 50 Hz | RGB, trained S1/student and qualified teacher data; this is a proprioception/action integration dataset |
| 6. Generalization | Same Session → CommandEvaluator → EvalRunner on live xarm-sim: 1/2 development and 1/2 held-out; measured stops in all four trials | Two placement timeouts; navigation extension documented, not run |
| 7. Operating experience | Desktop Arm, W/release, Stop Motion, recording/save and E-stop exercised; root-age race reproduced and fixed; 134 coordinator tests pass | Headset/hardware; continuous live object/contact feedback; exhaustive gripper/activation acceptance |
| 8. Delivery | Focused draft PRs, contracts, frozen results, manifests, complete baseline/failure videos and local evidence | Installed scene/blueprint integration, native binary provenance, production routine and full task acceptance |

## Frozen experiment and failures

[results.json](/docs/benchmarks/robot-loop-20261212/results.json) contains the G1 and xArm outcomes. The six G1 configurations are `candidate-01.json` through `candidate-06.json` beside this report.

Protocol v3 was frozen before optimization: development seeds 1000–1002, reserved seeds 2000–2004, maximum six candidates. Controller, world, physics, placement grading and gait criteria stayed fixed. A pass requires the physical task, at least three completed loaded swings per foot, loaded duration ≤30 s and slip ≤0.3 m per foot. A swing must last ≥0.08 s and clear ≥0.015 m; contact chatter is not a step. No seventh candidate or relaxed threshold was introduced.

Candidates 1–3 exhaust the wrist correction bound while lowering. Candidates 4–5 establish a grasp but fail the physical lift gate. Candidate 6 raises the lift, grasps and lifts, then loses bilateral contact while carrying. It was frozen for failure characterization, not accepted as an improvement. Its held-out supported distance is 1.529–1.742 m, with zero falls and three graded drops. The contact guard stops the other two cases before a graded airborne drop. None reaches released placement. Left loaded steps are zero in all five cases, left slip is 0.881–1.056 m, right slip is 0.290–0.358 m, and loaded time is 49.94–62.60 s.

The earlier seed-20 baseline completes 2.573 m of supported transport and release. It spends 80.42 s loaded, with 4/3 qualifying steps and 0.750/0.604 m slip. Initial raw touchdown counts of 48/31 were contact chatter; the qualified observer and exported dataset metadata use 4/3. This successful object outcome is poor walking and is not a held-out success of the new experiment.

The current program interpolates wrist/torso waypoints. It does not generate a coordinated human/object/foot trajectory. At seed-2000 contact loss, wrist tracking errors are approximately 9.2 cm and 6.2 cm. These describe the failure; they do not prove one controller defect or predict how properly retargeted loaded motion would perform.

[Recorded stage localization](/docs/benchmarks/robot-loop-20261212/failure-stage.json) narrows the contact failures:
one occurs in the second half of the extra 0.26 m wrist raise before turning,
three occur in the first turn segment and one in the last turn segment. These
are program stages 19, 20, 20, 23 and 20 for seeds 2000–2004. The finite program's
wrist goals are about 1.44 m high, versus measured heights of 1.32–1.36 m when
contact is lost. These are nominal program endpoints; the trace separately
retains streaming references and executed poses. This localizes an excessive
reach/turn transition to investigate. No ablation was run, so it does not prove
a single cause or resolve the separate loaded-gait failure. The frozen search
budget and scores remain unchanged.

[PD-demand diagnostics](/docs/benchmarks/robot-loop-20261212/pd-demand.json) are a post-hoc calculation from recorded joint state and issued targets, gains and feedforward at 50 Hz. The old baseline peaks at 165% of the saved plant's ankle torque limit; candidate 6's held-out runs peak at 118–131%. This is commanded PD demand, not measured hardware torque or substep applied simulation torque. It is not a new grading criterion or proof that saturation alone caused contact loss.

## Source qualification and the missing reference generator

The [Holosoma paper](https://arxiv.org/html/2611.40248v1) distinguishes local/global tracking and dense/sparse commands. Released inference runs dense commands; the pinned sparse implementation here is a fork extension. Its gait protocol supplies coherent walking references. A translated torso waypoint does not reproduce that protocol. Its retargeting pipeline also rejects clips that fail quality gates; optimizer convergence alone is insufficient.

The [official interaction retargeter](https://github.com/amazon-far/holosoma/blob/caf7fe462e21672b9ef68ed53682c7ec291a2236/src/holosoma_retargeting/holosoma_retargeting/src/interaction_mesh_retargeter.py) minimizes object-frame deformation with penetration, foot-sticking and joint constraints. Its object interaction example completed 196 frames at 30 Hz from `sub3_largebox_003`. That output uses the upstream box/robot model, not the apartment tote with Dex1-1 geometry. The actual apartment plant was separately exported and its joint/body layout inspected; this does not make the upstream output compatible with it.

The original 325-frame, 6.5 s unloaded source motion passed the existing fidelity screen on this plant in dense, three-point and five-point modes. Joint/root/wrist RMSE were respectively 0.118 rad/0.0456 m/0.0712 m, 0.184 rad/0.0403 m/0.0576 m and 0.152 rad/0.0465 m/0.0586 m. These trials contain no object carrying qualification. Native source pin: `d23af9b89225f1d99ab758ba571a638b12dc6ae7`; official base: `caf7fe462e21672b9ef68ed53682c7ec291a2236`.

Next task work: bind actual robot/contact frames and tote collision geometry into the interaction-retargeting path, qualify a loaded segment, then compose continuous approach/grasp/carry/place references with measured phase progress. Both hand targets must remain tied to one intended object pose while gait/contact timing remains coherent. That precedes another optimization protocol or corrective imitation. No synthetic foot oscillation or unqualified dense/sparse splice was added.

## Operator check and runtime limitations

A live restart reproduced a root-age race: odometry received after the control tick's timestamp was treated as expired, although capture age was 22 ms. Four deterministic interleaving tests failed before the fix and pass afterward. Holosoma now checks freshness after acquiring its input lock; reference integration retains the tick time. No transport or worker implementation changed for this fix.

In Spatial Desktop, Arm followed by a 0.7 s W press produced a 0.2 m/s command and about 11 cm of measured movement. Release returned the command to zero. Stop Motion returned to hold. Recording started and saved an episode. E-stop was acknowledged by the coordinator and both gripper backends; backend status latched the operator-stop fault. The stack was restarted afterward and checked in live hold without a fault, with all three camera views updating and Desktop input disarmed. See [operator-check.json](/docs/benchmarks/robot-loop-20261212/operator-check.json). This does not claim headset or physical-robot acceptance.

Restart also exposed an existing installation dependency: this live stack uses `DIMOS_NATIVE_DIR` pointing to `outputs/holosoma-integration-20261211/native-diagnostic`. Its map executable SHA-256 is `dbb807475aaeef38de8ceb7e524ea1cad10fbc215df00f2d653ec2d65e37af4d`. Omitting the override attempted a native build and stalled. The prior override was restored; this is unfinished packaging, not a reproducible release. Desktop restart without that environment remains unqualified.

## Reproduction and evidence

The canonical boundaries are:

* `dimos.autoresearch.session`: immutable candidate snapshots, budgets, development/freeze/held-out bookkeeping and unresolved-attempt recovery.
* `python -m dimos.evals.autoresearch --suite dimos.evals.suites.g1_tote_improvement --agent dimos.evals.agents.g1_tote`: Trial JSON → Evaluation JSON through existing EvalRunner.
* `python -m dimos.evals.autoresearch --suite dimos.evals.suites.arm_transfer --agent dimos.evals.agents.raw_arm`: the same boundary using existing live xArm workers and raw controls.
* `python -m dimos.robot.unitree.g1.tote_artifact SOURCE.json DEST.zip --source-revision COMMIT --lockfile uv.lock`: package program, actual checkpoint, semantic contract and lockfile.
* `python -m dimos.evals.environments.lib.tote_dataset TRIAL_DIRECTORY NEW_OUTPUT_DIRECTORY`: verify a completed physical trial and project measured state/issued commands through maintained dataprep.

Activate the declared environment: the live evaluator invokes the installed `dimos` executable. The first xArm attempt failed before process creation because it was absent from PATH; process inventory confirmed no owned robot stack, then an explicit recovery receipt was written before resuming. Module `results()` exposes attempts, including interrupted ones; cancellation does not silently clear the recovery gate.

xArm trials used a separate configured transport bus: `ZENOH_SCOUT_ADDR=224.0.0.224:17446`, `ZENOH_DOMAIN=dec188-xarm-probe`, `VIEWER=none`. These are current bare GlobalConfig environment names; `DIMOS_`-prefixed versions were ignored. Cameras were disabled only for these owned legacy xArm trials because the macOS GL renderer stalled. Their object-pose stream now publishes independently of rendering. The arm grader uses pose/lift/settling evidence, not force-qualified placement. Existing legacy scene asset delivery remains; no new LFS asset was added.

Local evidence lives under the operator state directory, `dimos/learning/20261212-contract`: `improvement-session`, `arm-session`, `g1-results.json`, candidate ZIPs, source manifests, full recordings and `baseline-dataset-v3`. `baseline-video/transfer.mp4` shows the complete old counter transfer and poor gait; `failure-video/transfer.mp4` shows candidate 6 losing its grasp on held-out seed 2000. Both render exact recorded states at original timing, without resimulation. Dataset schema records source hashes and recomputed gait. No student was trained. The original environment manifest header still labels the object pose as frozen after preparation, although feedback-enabled candidates actually receive continuous simulator pose/contact samples; candidate configuration and recordings preserve that behavior. The header is corrected for future trials, without rewriting the frozen records.

The experiment driver temporarily imported Session from its owner checkout and launched the G1 checkout's evaluator in a subprocess. This is cross-branch integration evidence, not a shipped parallel runner. The hardened dependency validator detects the editable root installation even when checkout metadata shadows it. Exact replay of the frozen G1 bundles requires their original dependency and controller-source contract, not the current adapter after its timing fix. A newly packaged candidate is a different artifact and does not inherit the frozen scores. Do not bypass that rejection. Wall time is recorded, but parent/session CPU excludes child/GPU costs. Zero evaluation model calls does not mean zero research-agent or machine cost.

## Installed-package qualification

Two fresh environments installed the actual wheel from pinned Git sources, with
no editable root or source-path injection. Imports were verified to come from
`site-packages`. The autoresearch owner at `da6713b255eddddb42b04a1643553cf90d91e2e7`
passes its 31 artifact/session/CLI tests there. The G1 loader at
`7d91153697f7b15ce5a176cbab5c7cfb3593d8b4` passes 18 artifact/program tests, repackages
candidate 6, validates the bundle and initializes the actual 30,630,143-byte
model with 29 named joints and lookahead offsets `[0, 2, 4, 6, 8]`. Extraction is
removed when its scope ends. See [owner evidence](/docs/benchmarks/robot-loop-20261212/installed-owner-evidence.json)
and [G1 evidence](/docs/benchmarks/robot-loop-20261212/installed-g1-evidence.json). This packaging check is not a new
optimization candidate, a physical trial or an improvement score.

The full G1 `holosoma,sim,unitree-dds` dependency installation also completed from
the pinned source and exported lock constraints. It required the overrides
already declared in `pyproject.toml`, including the existing GTSAM/pytest
workaround. The build used the repository's documented UI-less wheel option;
this does not qualify a complete Desktop distribution.

**The installed eval still cannot start.** Importing the shared blueprint eagerly
constructs all scene choices and accesses `scene.mounts.main`. The legacy
`LfsPath` then clones current main and fails to find
`data/.lfs/office_555_usd.tar.gz`, even for the intended kitchen eval. No LFS data
was restored and no sibling-checkout data override was added. This names the
remaining scene/blueprint delivery failure; the installed loader/model check
above does not conceal it. The live mapping binary override is a separate
remaining packaging issue.

Reproduce the installed G1 dependency boundary from the pinned source checkout:

```sh
uv export --frozen --extra holosoma --extra sim --extra unitree-dds \
  --group tests --no-emit-project --no-hashes --no-annotate --no-header \
  --output-file /tmp/dimos-constraints.txt
python - <<'PYTHON'
import tomllib
from pathlib import Path
config = tomllib.loads(Path("pyproject.toml").read_text())
Path("/tmp/dimos-overrides.txt").write_text(
    "\n".join(config["tool"]["uv"]["override-dependencies"]) + "\n"
)
PYTHON
uv venv --python 3.12 /tmp/dimos-package-check
DIMOS_ALLOW_MISSING_COCKPIT=1 CIBUILDWHEEL=1 GIT_LFS_SKIP_SMUDGE=1 \
uv pip install --python /tmp/dimos-package-check/bin/python \
  -c /tmp/dimos-constraints.txt --overrides /tmp/dimos-overrides.txt \
  'dimos[holosoma,sim,unitree-dds] @ git+ssh://git@github.com/dimensionalOS/dimos.git@7d91153697f7b15ce5a176cbab5c7cfb3593d8b4'
cd /tmp
/tmp/dimos-package-check/bin/python -I -c \
  'from dimos.evals.suites import g1_tote_improvement'
```

The final import reproduces the named asset failure; it is not presented as a
successful end-to-end command. Root dependencies and native model installation
are pinned normally. Migrating the scene delivery and resolving the older G1
parent branches remain necessary before a clean installation can run the task.

## Contributions and merge dependencies

* [PR #5513](https://github.com/dimensionalOS/dimos/pull/5513): existing collaborative autoresearch owner; authorship/history preserved.
* [PR #5921](https://github.com/dimensionalOS/dimos/pull/5921): bundles, attempt/recovery lifecycle and [ownership contract](/docs/usage/autoresearch/candidate-contracts.md); depends on #5513; 41 focused tests.
* [PR #5798](https://github.com/dimensionalOS/dimos/pull/5798): eval bridge and neutral program trace events; depends on the Session owner.
* [PR #5799](https://github.com/dimensionalOS/dimos/pull/5799): physical placement/carry and loaded gait measurements.
* [PR #5922](https://github.com/dimensionalOS/dimos/pull/5922): legacy tracked-body poses independent of camera rendering; 19 focused tests.
* [PR #5926](https://github.com/dimensionalOS/dimos/pull/5926): bounded xArm binding; depends on #5921/#5798/#5922; 12 focused tests and four measured live-worker trials. It does not replace the team's general CodePolicy arm engine.

The G1 integration branch `pim/feat/g1-tote-learning-loop` contains earlier unmerged policy/simulation work plus this checkpoint. The initial checkpoint changes 28 source/documentation files (+2,254/-55 before the evidence files), measured from entry commit `e441fc1bb40badfbdffe88e539bf3d71b2ffc319`. The complete branch differs from inspected main in 1,563 files, so it is preserved as a checkpoint, not submitted as one giant platform PR. The generic owner changes have the focused PRs above; G1-specific extraction and parent integration remain unfinished. Headset acceptance, continuously observed live object/contact feedback, orchestration completion/cancellation binding, native/runtime package installation and credible loaded carrying remain explicit blockers. Pushing this checkpoint does not remove them.
