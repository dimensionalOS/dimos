# Live Imitation in dimOS

Port of Stanford IRIS Lab's **Live Imitation: Robot Learning in Minutes** into dimOS:
online human-in-the-loop imitation learning where a policy trains continuously on a
local, LAN, or remote GPU while serving smooth 20 Hz action chunks to any dimOS manipulator stack.

## Architecture

```text
┌────────────────────────────────────────────────────────────────────────┐
│                       dimOS Robot Stack (dimos run)                    │
│                                                                        │
│  Cameras                               Arm & ControlCoordinator        │
│   • RealSenseCamera / OrbbecCamera      • A1ZConnection /              │
│   • WebcamModule (V4L2) / MuJoCo sim      PiperConnection / MuJoCo /   │
│            │                              MockJointConnection          │
│     In[Image] (external / wrist)        • ControlCoordinator           │
│            ▼                              (joint_trajectory_task)      │
│  ┌──────────────────────────────────────────▲───────────────────────┐  │
│  │  LiveImitationModule (dimos/imitation/live/module.py)            │  │
│  │   • Subscribes: coordinator_joint_state, external_image,         │  │
│  │                 wrist_image                                      │  │
│  │   • Commands:   PolicyControlSpec (execute / cancel trajectory)  │  │
│  │   • Optional:   GravityFloatSpec (0-grav hand-guiding float)     │  │
│  │   • Exposes:    LiveImitationControlSpec (@rpc state machine)    │  │
│  └───────────────▲───────────────────────────────────────┬──────────┘  │
└──────────────────┼───────────────────────────────────────┼─────────────┘
                   │ dimOS RPC (Dimos.connect + Spec)      │ TCP (dimos/inference/wire.py)
                   ▼                                       ▼
  ┌─────────────────────────────┐        ┌───────────────────────────────┐
  │ dimos imitation live        │        │ LiveLearnerServer             │
  │ control --gui (cli.py)      │        │ (learner.py + training/online)│
  │  2-step GUI + USB pedal     │        │  • OnlineChunkRuntime +       │
  │  (1/2/3 + clickable pills)  │        │    models/policy/ backends    │
  └─────────────────────────────┘        │  • 1-GPU Gate / multi-GPU     │
                                         │  • inference/chunking.py      │
                                         │    (poly2/poly3, auto-fetch)  │
                                         │  • episode.py (HDF5 + norm +  │
                                         │    checkpoint.pt)             │
                                         └───────────────────────────────┘
```

- **Robot Actor (`LiveImitationModule`, `blueprints.py`):** 20 Hz loop driving any arm via `PolicyControlSpec`, optional 0-grav hand-guiding via `GravityFloatSpec`, auto-tuned chunk prefetching (`dimos/inference/chunking.py`), `poly2` smoothing, safety filtering, and live takeover / hand-back.
- **GPU Learner (`LiveLearnerServer`, `learner.py`):** Runs on top of the shared [online post-training runtime](../../training/online/README.md) (`dimos/models/policy/`, `dimos/inference/`, `dimos/training/online/`) with `live_diffusion` as the default backend.

## Quick Start

Install extras (in a checkout, `uv sync` also installs the default `tests` group which includes PyTorch; for minimal/wheel installs or `--no-default-groups`, also install `torch` via `--extra perception` or `uv pip install torch`). For local `127.0.0.1` runs, leaving `LI_TOKEN` unset automatically creates a `0o600` per-user auth token shared between same-user local processes (blocking other local UIDs on shared GPU hosts), or you can set `export LI_TOKEN=my-token` explicitly:

```bash
uv sync --extra learning --extra control
```

**Terminal 1 — Learner:**

```bash
dimos imitation live learner --run runs/my_task --port 8299 --autonorm 10 --replay-weight 3
```

**Terminal 2 — Robot Stack (pick one):**

```bash
# Galaxea A1Z (D435i external + D405 wrist; 0-grav float when A1Z exposes GravityFloatSpec)
dimos run live-imitation-a1z --can-port a1zcan \
  --ExternalCamera.hardware.camera-index /dev/video8 \
  --WristCamera.hardware.camera-index /dev/video14

# AgileX Piper (RealSense external + Orbbec wrist; 0-grav float when Piper exposes GravityFloatSpec; add --ExternalCamera.fps 15 on USB 2.0)
dimos run live-imitation-piper --can-port can0 --choice camera=dual

# MuJoCo simulation (no hardware)
dimos --simulation run live-imitation-piper

# Dry-run mock arm (camera=webcam automatically configures single-camera external input)
dimos run live-imitation-piper --choice arm=mock --choice camera=webcam
```

*(Pass `--LiveImitation.task-config-path runs/my_task/task.json` to persist start pose and camera crops across restarts. Arms without `GravityFloatSpec` reject setup float preview explicitly and keep motor hold during human recording for external teleop/mock/sim.)*

**Terminal 3 — 2-Step GUI + Foot Pedal Controls:**

```bash
dimos imitation live control --gui
```

- **Step 1 (Setup):** `1` toggles 0-grav float to position the arm; `Arrows/WASD` + `+/-` + `c` frame square crops; `Enter` saves and locks (`Tab` returns from `READY`).
- **Step 2 (Teach & Rollout):** `1` starts an episode and toggles `POLICY <-> HUMAN` takeover live; `3` saves **SUCCESS** (background upload); `2` **DISCARDS** active episode; `x` undoes the last **saved** episode; `g` reset pose; `r` hands-free replay; `o` first-frame ghost overlay; `m` toggle default start mode.

> **Remote GPU & Custom Backends:** Set a shared token (`export LI_TOKEN=<secret>`) on both the GPU host and the robot host, keep the learner bound to `127.0.0.1`, and forward it over an encrypted SSH tunnel (`ssh -L 8299:127.0.0.1:8299 <user>@<gpu-host>`). Alternatively, bind remotely with `--host 0.0.0.0 --tls-cert cert.pem --tls-key key.pem` (and `LI_TOKEN` set) on the learner and `--LiveImitation.learner-address <host>:8299 --LiveImitation.tls true --LiveImitation.tls-ca ca.pem` on the robot (`prefetch` auto-tunes from measured RTT; non-loopback connections always require `LI_TOKEN`, and unencrypted remote TCP is rejected by default). Local `127.0.0.1` sessions on the same host automatically use a `0o600` per-user token when `LI_TOKEN` is unset. See [dimos/training/online/README.md](../../training/online/README.md) for GPU probing, multi-GPU splits, `--backend`, and remote `bf16` weight sync.
>
> **Tip (Ubuntu Wi-Fi latency):** Ubuntu enables Wi-Fi power-save by default (100 ms beacon sleep ticks), adding 50–250 ms of LAN chunk RTT. Use Ethernet or disable power-save on both machines (`sudo iw dev <wifi-iface> set power_save off`, or `wifi.powersave = 2` in `/etc/NetworkManager/conf.d/wifi-powersave-off.conf`).

## Clean, Offline Train, Fine-Tune, and Frozen Eval

- **Online training:** starts automatically once `autonorm` successful demos upload (`Ctrl+C` saves `checkpoint.pt` cleanly). Pass `--include-policy` to also train on successful autonomous rollout segments (masking the pre-takeover window).
- **Clean boundary pauses:** trims motionless head/tail pauses per segment (`>= 0.25 s` human, `>= 0.5 s` replay) while keeping interior alignments intact:
  ```bash
  dimos imitation live clean --src runs/my_task --dst runs/my_task_clean --autonorm 10
  ```
- **Offline train / resume / fine-tune** (pass `--init-checkpoint <ckpt.pt>` to initialize weights for a new task with fresh optimizer state):
  ```bash
  dimos imitation live train --run runs/my_task_clean --steps 5000 --batch 512 --micro 256 --replay-weight 3
  ```
- **Frozen evaluation** (serve checkpoint without updating weights; tune `--liveimitation.smoothing poly2` and `--liveimitation.goal-time 2.0..3.0` on the actor):
  ```bash
  dimos imitation live learner --run runs/my_task_clean --port 8299 --frozen
  ```

## Adapting to Another Robot Arm

Attach `LiveImitationModule` to any arm whose `ControlCoordinator` exposes `joint_trajectory` and `coordinator_joint_state`:

```python
from dimos.imitation.live.blueprints import build_live_imitation_blueprint

my_live_bp = build_live_imitation_blueprint(
    my_arm_coordinator_blueprint,
    joint_names=["arm/joint1", "arm/joint2", "arm/joint3", "arm/joint4", "arm/joint5", "arm/joint6", "arm/gripper"],
    cameras=["external"],
    camera_modules=my_camera_blueprint,
)
```

## References

- **Live Imitation: Robot Learning in Minutes** — Aneesh Muppidi, Lars Ankile, John Hua Yao, Ajay Sridhar, Ji Woong Kim, and Chelsea Finn (Stanford IRIS Lab).
  [Paper](https://aneeshers.github.io/live-imitation/assets/live_imitation.pdf) | [Project Website](https://aneeshers.github.io/live-imitation/) | [Reference Code](https://github.com/Aneeshers/live-imitation)
- **Adapted from Stanford Live Imitation:** online HG-DAgger teaching/takeover loop, 20 Hz chunk prefetching with `poly2` smoothing and accel safety filtering, and the ResNet-34 (GroupNorm) + 3-block MLP DDIM recipe.
- **DimOS additions:** hardware-agnostic `ControlCoordinator` + `PolicyControlSpec` + `GravityFloatSpec` integration (Galaxea A1Z, AgileX Piper, MuJoCo sim, mock), shared `dimos/models/policy/` + `dimos/inference/` + `dimos/training/online/` runtime (1-GPU `InferenceGate`, multi-GPU split, `FrozenBaseResidualModel`, external `pkg.mod:factory` loaders, GPU probe, auto-prefetch, and compact `bf16` remote weight sync), 2-step pedal GUI, boundary-only dead-pause cleaning, and saved-episode replay rollback.
