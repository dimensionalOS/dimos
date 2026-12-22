# System Requirements

Install dimOS with the [official installer](/docs/installation/index.md). It provisions Python and system dependencies for the supported installation paths. [What to install](/docs/installation/packages.md) compares it with the AppImage and the `dimos-*` packages.

The `main` branch supports Python 3.10 (3.10.12 or newer), 3.11 (3.11.4 or newer), 3.12, 3.13 and 3.14. For dimOS 0.0.16.post1, use 3.10 through 3.12 with the same minimum patch versions.

## Hardware

| Component | Minimum | Recommended |
|-----------|---------|-------------|
| GPU | NVIDIA RTX 3000+ (8 GB VRAM) | RTX 4070+ (12 GB+ VRAM) |
| CPU | 8-core Intel / AMD | 12+ cores |
| RAM | 16 GB | 32 GB+ |
| Disk | 10 GB SSD | 25 GB+ SSD |
| OS | Ubuntu 22.04, macOS 15+ | Ubuntu 26.04 |

> GPU is optional for basic robot control. Required for perception, VLMs, and AI features.

For [`ROSTransport`](/packages/dimos-core/docs/usage/transports/index.md#using-transports-with-blueprints), match the dimOS interpreter to the [Python version used by ROS 2](https://github.com/ros2/ros2_documentation/blob/jazzy/source/How-To-Guides/Using-Python-Packages.rst). The packaged `rclpy` extension depends on it. On Ubuntu outside Nix, the [installer](/docs/installation/index.md#choose-a-mode) defaults to Python 3.12 in library mode and 3.14 in developer mode.

- **Ubuntu 24.04 / Jazzy:** use CPython 3.12, including for source checkouts. For manual setup, use `uv venv --python 3.12`.
- **Ubuntu 26.04 / Lyrical:** use CPython 3.14 with a checkout of `main`. The published dimOS 0.0.16.post1 package requires Python below 3.13.

## Tested Configurations

| Config | GPU | CPU | RAM | Status |
|--------|-----|-----|-----|--------|
| Dev workstation | RTX 4090 (24 GB) | i9-13900K | 64 GB | ✅ Primary dev |
| Mid-range | RTX 4070 (12 GB) | i7-12700 | 32 GB | ✅ Tested |
| Laptop | RTX 4060 Mobile (8 GB) | i7-13700H | 16 GB | ✅ Tested |
| Headless server | No GPU | Xeon | 32 GB | ✅ Control only |
| Jetson AGX Orin | Orin (32 GB shared) | ARM A78AE | 32 GB | ✅ Tested |
| Jetson Orin Nano | Orin (8 GB shared) | ARM A78AE | 8 GB | 🟧 Experimental |

## Dependency Tiers

The macOS 15 minimum follows the current dependencies: Python 3.14 needs Drake 1.47 or newer, which only ships Apple Silicon wheels for macOS 15. See the [macOS installation guide](/docs/installation/osx.md).

A checkout installs every package with `uv sync`. The AppImage holds every package. Neither has tiers to choose from. [What to install](/docs/installation/packages.md) lists the few extras that a checkout leaves out, and the `dimos-*` packages for your own code.

The table below is about dimOS 0.0.16.post1, the last release that was one package. Library mode of the installer installs it. Choose its extras with `--extras`:

```bash
curl -fsSL https://raw.githubusercontent.com/dimensionalOS/dimos/main/scripts/install.sh | bash -s -- --mode library --extras base,unitree,sim
```

| Extra of 0.0.16.post1 | What it adds | Key packages | GPU? |
|-------|-------------|--------------|------|
| *(core)* | Transport, streams, CLI, blueprints, occupancy maps | lcm, numpy, scipy, opencv, open3d, numba, Pinocchio, typer, textual | No |
| `agents` | LLM agent, speech, tool use | langchain, openai, ollama, faster-whisper | No |
| `perception` | Object detection, VLMs, tracking | transformers, edgetam, moondream | **Yes** |
| `visualization` | Rerun viewer + bridge | rerun-sdk, dimos-viewer | No |
| `web` | FastAPI web interface, audio | fastapi, uvicorn, av | No |
| `sim` | MuJoCo simulation | mujoco, mjcf-to-urdf, pygame | No |
| `unitree` | Unitree Go2 / G1 support | unitree-webrtc-connect | No |
| `unitree-dds` | Unitree DDS bridge (superset of 'unitree') | unitree-sdk2py, cyclonedds | No |
| `drone` | DJI Tello / MAVLink drones | pymavlink | No |
| `manipulation` | Arm planning + control | Drake, piper-sdk, xarm-sdk | No |
| `mapping` | GTSAM-backed pose graph optimization (relocalization) | gtsam-extended | No |
| `cuda` | GPU inference and mesh generation | onnxruntime-gpu, warp-lang | **Yes** |
| `cpu` | CPU inference backend | onnxruntime | No |
| `misc` | Extra models, embeddings, hardware SDKs | edgetam, timm, xarm-sdk | Varies |
| `base` | Standard stack (agents + web + perception + visualization) | langchain, fastapi, rerun-sdk | Varies |
| `dds` | DDS transport (CycloneDDS) | cyclonedds | No |

### Upgrading GTSAM in a checkout

Go2 replay uses the `pgo` extra of `dimos-navigation`. The old `gtsam-extended` fork and upstream `gtsam` install files under the same `gtsam/` directory. If you used the fork, remove it **before** installing upstream GTSAM. Run these commands from the checkout root with its `.venv` active.

```sh skip
uv pip uninstall gtsam-extended &&
  uv sync --package dimos-navigation --extra pgo --inexact --reinstall-package gtsam &&
  python -c 'from gtsam import Pose3; print(Pose3().translation())'
```

The reinstall also restores shared files if you already removed the fork after upgrading.

### YOLO is opt-in

The detection modules use [D-FINE](https://huggingface.co/ustc-community/dfine-small-coco) by default. Its code and its weights have an Apache-2.0 licence.

The YOLO detectors (`Yolo2DDetector`, `YoloPersonDetector`, `Yoloe2DDetector`) need [Ultralytics](https://github.com/ultralytics/ultralytics). Ultralytics and its model weights are licensed under AGPL-3.0, so dimOS does not ship them. `uv sync` does not install them. dimOS 0.0.16.post1 is the exception: its `perception` extra installs Ultralytics. Install the `yolo` extra of `dimos-models` yourself. In a checkout:

```sh skip
uv sync --package dimos-models --extra yolo --inexact
```

From PyPI it is `pip install 'dimos-models[yolo]'`.

On first use, dimOS downloads YOLO detector checkpoints into `~/.cache/dimos/ultralytics`. YOLO-E text prompts use the CLIP tokenizer included in the `yolo` extra. For the YOLO-E 11 models, Ultralytics also looks for `mobileclip_blt.ts` in the working directory or its configured `weights_dir`. If missing, it downloads this text encoder into the working directory. For offline runs, place the encoder in either location before starting the detector.

## Headless / Server Environments

The Ubuntu installer includes `libgl1` and `libegl1` for visualization imports on headless servers.

Nix users (`nix develop`) don't need this. The flake provides `libGL`, `libGLU`, and `mesa`.
