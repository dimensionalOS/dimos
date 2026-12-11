# G1 tracker fidelity evaluations

These are deterministic, offline cases in the current `EvalCase` / `Environment`
/ `EvalSubject` framework. They compose the existing G1 meta-blueprint's apartment,
Dex hands and camera masses, then use sim2's MuJoCo backend without starting module
workers or connecting to a robot. Cameras are not rendered in this suite. Live
Desktop/AVP controls, latency, camera performance and tote manipulation require
separate acceptance cases.

Install the simulation and CPU inference dependencies and download models explicitly:

```bash
uv sync --extra sim --extra cpu --extra holosoma
dimos-holosoma-models
dimos-humanoid-gpt-models
dimos-sonic-models
python -m dimos.evals.environments.g1_tracking
```

The reference installer pins an upstream Git revision and SHA256; evaluation never
downloads weights or motions. Scene assets use the existing `kitchen_living` scene
and normal DimOS LFS archive; no absolute authoring-checkout path or saved world
from an earlier live run is required. Upstream ownership of the authoring sources
remains separate from the packaged runtime asset.

Run the identical three-seed suite for each desired policy:

```bash
dimos evals run dimos.evals.suites.g1_tracker_dense \
  --agent dimos.evals.agents.g1_tracker --set policy=holosoma_local
```

Other values are `sonic`, `humanoid_gpt`, `holosoma_global_mocap` and
`holosoma_global_superodom`. All use the **same Model15/Dex plant**, physics timestep,
325-frame/50 Hz motion and initial-state perturbations. SONIC/HGPT's ordinary live
choices still use their original plant. This comparison therefore measures a
specific shared plant/reference contract; it does not rank general stability or
replace each policy's deployment qualification.
Both Global configurations receive simulator-truth root state. Selecting the
SuperOdom checkpoint does not run an estimated localization source in this suite.
The public upstream motion is not asserted to be held out from policy training.

Each policy retains its own trained gains/history. HGPT consumes matched dense
poses without its clip low-pass filter; SONIC uses joint-based encoder mode 0;
Holosoma uses its dense reference interface. Reference headings and XY origins are
aligned once at the start. Pelvis-origin world velocity and pelvis-frame gyro are
sampled from MuJoCo `XBODY`; `BODY` would instead use the offset inertial frame.

Seeds 0, 1 and 2 add 0.003 rad standard-deviation joint-position noise at reset.
Before scoring, `DENSE_LIMITS` declares: pelvis height at least 0.45 m, peak joint
speed at most 35 rad/s, joint RMSE at most 0.35 rad, root position RMSE at most
0.25 m and world wrist position RMSE at most 0.15 m. Every gate and all 325 frames
must pass. These are coarse imitation gates, not tote-placement tolerances.
Orientation errors and pelvis-relative wrist errors are also reported, without
retroactively adding pass thresholds. A local policy can follow joints well while
drifting in world space; inspect both measurements.

The root-delay experiment holds encoder and gyro observations current while
delaying root pose/velocity by zero or one policy frame (20 ms), for the same three
seeds. It accepts only the Global subjects:

```bash
dimos evals run dimos.evals.suites.g1_tracker_root_delay \
  --agent dimos.evals.agents.g1_tracker --set policy=holosoma_global_superodom
```

It is a controlled sensitivity experiment, not a reconstruction of a historical
dropout, estimated localization, or permission to add a delay to live control.

The normal runner writes results/ATIF trajectories under the DimOS state directory.
Trajectory request/response paths point to the manifest and metrics. The adjacent
`plant.mjb` and mem2 `recording.db` contain the exact compiled plant and per-frame
state, reference, command/gains and inference timings. Full qpos/qvel, measured
keypoints and orientations allow replay; the manifest records models, motion,
plant/scene hashes, package versions, native install revision, seed and thresholds.
Simulation capture time is not wall time; these inference timings exclude cameras
and do not establish live throughput.

Summarize normal run directories without rerunning physics or rescoring failures:

```bash
python -m dimos.evals.reports.g1_tracking /path/to/run-one /path/to/run-two \
  --output /path/to/comparison
```

The output contains the trial-level JSON, a Markdown table and an SVG figure.
Render a case's saved full state without rerunning inference:

```bash
python -m dimos.evals.reports.g1_tracking_video /path/to/case/trajectory.json \
  --output /path/to/review.mp4
```

Pink markers show requested wrist positions. This review uses MuJoCo's classic
renderer with display lighting; some materials differ from the live Filament cameras.
Report baseline and root-delay runs separately to keep the conditions clear.
Keep failed trials and infrastructure errors. Three nearby initial states on one
motion are a narrow comparison, not a population reliability estimate.
