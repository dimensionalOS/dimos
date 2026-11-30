# R1 Pro with LingBot camera mapping

`r1pro-lingbot-nav` is a runnable R1 stack. LingBot-Map 2.0 replaces
`R1ProHeadDepth` and its depth2depth/floor-prior processing. Mid-360, Point-LIO,
robot-body clearing, the native voxel map, MLS planner, follower and chassis
coordinator remain connected. The follower gets only Point-LIO base poses;
wheel odometry stays on a separate topic.

Camera mapping ran at real-time speed on both the moving Sim2 fixture and a
stationary real R1 recording. **Driving is not established:** the Sim2 navigation
goal was blocked because the start and goal could not connect through mapped
floor. The planner sent no path and the follower stayed stopped. This is a
floor-coverage/planning issue to investigate, not evidence that follower tuning
alone will make the robot drive.

## Run on the R1

Install DimOS with its R1/native dependencies as for `r1pro-nav`. Install
[LingBot-Map 2.0](https://github.com/Robbyant/lingbot-map-v2#installation) in a
separate GPU environment and download its paired `model_weights.pt` and
`config.json`. The tested source is `e6d48aa9792c69ba7e8572c183bf8819b4fd4c1c`;
the weights SHA-256 is
`d3ae62a09d3caaeb0947c4372f6fb23a4c0e85304867fa9702948ba030310e27`.
The upstream code and weights carry CC BY-NC 4.0; neither is bundled here.

Set `LINGBOT_PYTHON`, `LINGBOT_CHECKPOINT`, and `LINGBOT_SOURCE` to the GPU
interpreter, weights file and LingBot checkout. From this DimOS checkout:

```bash skip
dimos run r1pro-lingbot-nav \
  --lingbotdepth.worker-python "$LINGBOT_PYTHON" \
  --lingbotdepth.checkpoint "$LINGBOT_CHECKPOINT" \
  --lingbotdepth.source-dir "$LINGBOT_SOURCE"
```

`--lingbotdepth.source-dir` is optional if LingBot is installed in that
interpreter. `--lingbotdepth.cuda-home` selects the worker's CUDA toolkit when
needed. The tested RTX 5090 setup used Torch 2.8/cu128, FlashInfer 0.6.15 and a
CUDA 12.9 compiler. GPU dependencies do not change the DimOS environment.

After startup, `dimos shell` exposes the modules.
`app.get_module("lingbotdepth").status()` reports
whether the module is waiting for camera calibration, capture-time TF, measured
LiDAR, scale calibration, or mapping. It also reports scale, published clouds,
stale drops and stream resets. A worker failure is reported as `worker failed`.
Use the planner module's `go_to` RPC with a `PoseStamped`, or the normal
navigation UI, after inspecting the map.

## How camera points enter the map

Raw left-head JPEGs are rectified using the live CameraInfo. LingBot predicts
depth and confidence from that image stream. Known camera intrinsics, including
the model's resize/crop, determine each ray. A prefix of 20 valid measured
LiDAR/image pairs supplies a frozen metric scale. Camera clouds cannot enter
their own scale calibration.

Each cloud keeps the source image's timestamp and optical frame. The native map
places it with capture-time Point-LIO/head transforms. LingBot's estimated poses
and intrinsics do not replace measured robot localization/calibration. Points
below the floor are retained down to the configured minimum height; depth is
never snapped onto a fitted floor plane. LiDAR supplies taller obstacles.

Both measured and camera clouds pass through the same URDF body filter. The
router sends both to the voxel map, sends only measured LiDAR back to scale
calibration, and exposes camera points separately as `inferred_cloud`.

The async image handler keeps only the newest waiting image, and clouds older
than one second are dropped. Scale calibration emits no camera points. At the
configured model capacity (256 accepted images by default), or after a camera
change/clock gap, the stream restarts and recalibrates; LiDAR mapping continues.
This bounds model memory but creates a camera-coverage pause of roughly four
seconds at 5 Hz. Longer runs may need a different capacity for the available GPU.

MLS surface closing is disabled in this stack because the previous comparison
showed it creating surfaces over a real opening. Sparse observed floor can
therefore leave the planner blocked. Missing floor coverage and footprint
clearance still need attention before relying on autonomous navigation.

## Repeat the replay

The [fixture generator](/misc/experiments/lingbot_r1pro/generate_sim.py) uses the
separate Sim2 branch `pim/feat/sim2-e-g1`, pinned at
`018ef87f6cd9503f529d05e1f83e3f4410e24d78`, with dimos-lcm revision
`e63ced404498e82e77963ab81649204054e80473`. Run it with that checkout's simulation
environment; this DimOS base does not contain Sim2. Set `SIM2_SOURCE`,
`SIM2_PYTHON`, `DIMOS_SOURCE` and an empty `LINGBOT_DATASET` directory:

```bash skip
cd "$SIM2_SOURCE"
PYTHONPATH="$SIM2_SOURCE" MUJOCO_GL=egl "$SIM2_PYTHON" \
  "$DIMOS_SOURCE/misc/experiments/lingbot_r1pro/generate_sim.py" \
  "$LINGBOT_DATASET"
```

Run the installed `dimos-lingbot-replay` command (or
`python -m dimos.perception.lingbot.demo_replay` from this checkout). Set
`LINGBOT_RESULTS` to an output directory:

```bash skip
dimos-lingbot-replay \
  --dataset "$LINGBOT_DATASET" \
  --checkpoint "$LINGBOT_CHECKPOINT" \
  --worker-python "$LINGBOT_PYTHON" \
  --source-dir "$LINGBOT_SOURCE" \
  --output "$LINGBOT_RESULTS" \
  --goal 1.0 1.2
```

This starts the actual replay blueprint, replays at capture cadence, requests
the goal after 45 images, saves `result.json` and `final_map.npz`, and shuts down
all workers. Omit `--goal` for mapping only. `--max-frames 48` exercises stream
rollover. `--native-bin-dir` can select an existing directory containing
`voxel_ray_tracing` and `mls_planner`; otherwise normal native build/install
resolution applies. `--cuda-home` is also available.

For interactive use, run `dimos run r1pro-lingbot-replay` with the equivalent
scoped options, for example `--lingbot-replay/lingbotreplay.dataset` and
`--lingbot-replay/lingbotdepth.checkpoint`. After startup, call
`app.get_module("lingbot_replay/lingbotreplay").play()` from `dimos shell`.
All replay streams, including TF and commands, live under
`lingbot_replay/`; there is no hardware connection.

Fixtures contain `metadata.json` with raw `camera_K`, `camera_D`, `camera_size`
and optional `frame_id`; JPEGs in `rgb/`; and matching numbered NPZs in `truth/`
with `pose`, `base_pose`, `time`. LiDAR NPZs in `lidar/` contain sensor-frame
`points`, `pose`, `time` and must already exclude the robot body. Poses are 4×4
world-from-sensor/base matrices; times share one capture origin. Extracted real
recordings can use `poses/` and `raw_rgb/` instead. Replay never reads truth depth.

## Measured results, 1 December 2026

These are new runs through the stack, distinct from the earlier offline map
comparison. Exact source pins and outputs are in
[stack-results.json](/misc/experiments/lingbot_r1pro/stack-results.json).

| Replay | Input images / scans | Camera clouds published | Camera-to-cloud p95 | Result |
|---|---:|---:|---:|---|
| Moving Sim2, 24 s | 120 / 240 | 98 | 101 ms | 40,677 global map points; navigation goal blocked |
| Real R1, near stationary | 74 / 108 | 50 | 87 ms | 30,477 global map points; no goal requested |
| Sim2, 48-frame capacity | 120 / 240 | 57 | 109 ms | Two resets; mapping resumed after each |

There were no stale published clouds in these runs. Different cloud totals
reflect calibration and latest-image coalescing. The 56 passing tests cover
timestamp/frame preservation, measured-only calibration, delayed model batches,
reset/cancellation, branch wiring, native voxel/planner behavior and the existing
follower's path/cancel behavior. Replay does not exercise hardware Point-LIO,
R1 body clearing or closed-loop robot dynamics.
