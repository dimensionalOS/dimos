# R1 Pro with LingBot camera mapping

Branch: `pim/feat/r1pro-lingbot-nav`, updated to main on December 1, 2026.
The other handoff branches are `pim/feat/r1pro-joylo-sim2` for teleop/simulation
and `pim/feat/r1pro-front-lidar-nav` for measured LiDAR from the taped front mount.

`r1pro-lingbot-nav` tests whether depth inferred from a sequence of camera images
gives the R1 better floor coverage. **It changes the camera input to navigation;
it does not replace the navigation system.**

| Part | What this branch does |
|---|---|
| Camera depth | Replaces `R1ProHeadDepth` and its depth2depth/floor prior with LingBot-Map 2.0. |
| Metric scale | Fits one scale from 20 valid measured LiDAR/image pairs per model stream. |
| Robot localization | Keeps Mid-360 + Point-LIO; ignores LingBot's predicted camera poses. |
| Map | Keeps URDF body clearing and the native ray-traced voxel mapper. |
| Planning | Keeps MLS, with surface closing disabled so it cannot fill real openings. |
| Motion | Keeps the holonomic follower and chassis coordinator. The follower receives only Point-LIO base poses, on a separate topic from wheel odometry. |

**What has been demonstrated:** the camera-to-map pipeline ran at real-time
speed on an **RTX 5090**, using simulated images and a nearly stationary real R1
recording. Separately, the actual model worker now runs on the R1's **Jetson
Orin**; see the onboard measurements below. A live launch produced the LiDAR map,
but LingBot published only two inferred clouds in its first 113 processed frames.
Sustained camera mapping and navigation remain unvalidated.

**What has not been demonstrated:** reliable navigation. The simulated goal was
blocked because start and goal could not connect through mapped floor. No path
was published and the follower stayed stopped. The earlier R1 route oscillation
also remains relevant: replacing camera depth does not by itself establish that
map updates, route selection and transitions between paths are stable.

## Run on the R1

The hardware blueprint currently uses the **factory chassis Mid-360 and its
URDF mount**. It does not include the separately calibrated, taped front LiDAR
from the November 28 experiment. Changing the sensor IP alone would leave the
mount transform wrong.

Install DimOS with its R1/native dependencies as for `r1pro-nav`. Install
[LingBot-Map 2.0](https://github.com/Robbyant/lingbot-map-v2#installation) in a
separate GPU environment and download its paired `model_weights.pt` and
`config.json`. The tested source is `e6d48aa9792c69ba7e8572c183bf8819b4fd4c1c`;
the weights SHA-256 is
`d3ae62a09d3caaeb0947c4372f6fb23a4c0e85304867fa9702948ba030310e27`.
The upstream code and weights carry CC BY-NC 4.0; neither is bundled here. This
licensing constraint must be resolved before packaging them for commercial use.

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
CUDA 12.9 compiler. GPU dependencies do not change the DimOS environment. The
desktop installation command is not a Jetson installation recipe. The onboard
test required a Jetson PyTorch build and Jetson-specific CUDA libraries; generic
ARM64 cuBLAS/cuDNN wheels did not work in this environment.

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

## RTX 5090 replay results, 1 December 2026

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

## R1 Orin check, 30 November 2026 (Pacific)

The branch is installed at `/home/nvidia/dimos-r1pro-lingbot-nav`, pinned to
`e1ea15cf58f06097fb4fbdd7155f9158b1c447a3`. The actual `LingBotClient` and worker
were exercised on the robot with 19 recorded left-head JPEGs and their camera
calibration. Longer runs cycle those images to measure context growth and
reset behavior; they are **not mapping-accuracy tests**. Input is rectified to
480×384, model output is 512×288, and capacity is the default 256 frames.

| Worker measurement | Result |
|---|---:|
| Requests / returned depth frames, including one reset | 272 / 272; all finite |
| Early stream, requests 8–31: median / p95 | 376 / 411 ms |
| Full history, requests 192–255: median / p95 | 518 / 527 ms |
| Full-history inference ceiling, excluding other pipeline stages | 1.93 Hz |
| Reset RPC / first eight-image batch after reset | 2.5 ms / 2.09 s |
| Peak whole-system RAM / junction temperature during this run | 17,964 MiB / 44.9 °C |

Individual-frame worker requests stayed below 532 ms, but cannot sustain the
configured 5 Hz. These timings include worker IPC and returned depth; they
exclude camera capture, rectification, scale fitting, mapping and planning.
Live capture-to-map age must still be checked against the one-second deadline.
The RAM figure includes the rest of the system, not only LingBot.

The working environment uses Python 3.10, Jetson Torch 2.8/cu126, FlashInfer
0.6.15, NumPy 1.26.4, Jetson cuDNN 9.3 and cuBLAS 12.6. NVIDIA's
[CUDA compatibility package](https://docs.nvidia.com/cuda/cuda-for-tegra-appnote/)
and CUDA 12.6 compiler are extracted under a user-owned prefix;
the worker alone selects those libraries. The robot's system CUDA 12.2,
JetPack, existing applications and power mode were not changed. Exact pins,
package checksums, launcher and timings are in
[orin-results.json](/misc/experiments/lingbot_r1pro/orin-results.json).
This is an isolated deployment experiment, not yet an automated package install.

The selected worker interpreter is
`/home/nvidia/.local/state/dimos/lingbot-r1pro-20261130/gpu-python`;
weights are `/home/nvidia/.cache/lingbot-map-v2/model_weights.pt` and source is
`/home/nvidia/lingbot-map-v2`. The launcher sets the GPU environment's `PATH`,
`CUDA_HOME` and `LD_LIBRARY_PATH`; selecting the bare venv Python bypasses them.

Model loading takes about 23 seconds. The first eight-image request took
130 seconds when FlashInfer compiled its kernels for the first time, exceeding
the module's default 120-second request timeout. The test used a 600-second
timeout. Provisioning must warm this cache or explicitly allow the initial
compile; these timings must not be presented as ordinary frame latency.

With compiled kernels cached, the first batch still took 8.32 seconds. That is
longer than the five-second capture-gap reset threshold. Live startup subsequently
confirmed one such reset. The batch after an explicit reset took 2.09 seconds.

### First live launch

Run `20261201-085045-783b-r1pro-lingbot-nav` uses the factory LiDAR and the
existing Spatial Desktop. The main runtime uses Python 3.10 for ROS Humble,
with the frozen `web` and `planning` extras and the vendor ROS overlay sourced.
Native modules were built from this checkout through their Nix packages
(the `jetson` variant for V4L2). Recording is off; no driving command was sent.
Normal vendor startup invokes `jetson_clocks`.

Startup exposed a wiring error: `enable_imu=False` still selected a coordinator
that required chassis IMU readings. The control composition now selects a
joint-feedback-only coordinator for that configuration. Two regression cases
cover the enabled and disabled configurations.

A six-second onboard sample received 60 measured clouds and 60 local maps.
The last local map had 27,238 points and was 99 ms old; the global map had
28,418 points. Both head cameras ran near 30 Hz. The right wrist's configured
device path was absent; its stream was unavailable.

LingBot eventually accepted a scale of 6.146 with spread 0.497 (limit 0.500),
but at 113 processed frames it had published only two inferred clouds and
discarded 15 for exceeding the one-second age limit. Capture-time TF misses
also occurred. The stack runs, but sustained inferred-depth delivery remains
unresolved. The LiDAR map must not be mistaken for successful LingBot mapping;
floor/obstacle quality and closed-loop navigation have not been validated.
