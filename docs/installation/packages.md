# What to install

dimOS comes in two forms. The whole system runs a robot. The `dimos-*` packages are
libraries to build on.

| You want to | Install |
|---|---|
| Run a robot, a simulation or a replay | [The whole system](#the-whole-system): the AppImage, or a checkout with `uv sync` |
| Write your own code on top of dimOS | In a checkout, sync [the packages](#the-packages) your code imports |
| Change dimOS itself | A checkout with `uv sync` |

`pip install dimos` and library mode of the [installer](/docs/installation/index.md) install
dimOS 0.0.16.post1, the final single-package release. Choose its
[extras](/docs/requirements.md#dependency-tiers) in a separate environment.

## The whole system

The whole system is every package, the gateway and the blueprints that join packages. It
is never published to PyPI. There are two ways to get it.

| Way | For | How |
|---|---|---|
| AppImage | A Linux workstation or a Jetson AGX Thor. Runs offline | [AppImage README](/packaging/appimage/README.md) |
| Checkout | Every supported platform, and development | The [installer](/docs/installation/index.md) in developer mode, or the steps below |

```sh skip
GIT_LFS_SKIP_SMUDGE=1 git clone https://github.com/dimensionalOS/dimos.git
cd dimos
uv sync
uv run dimos --replay run unitree-go2
```

The system packages that this needs are in the guide of each platform:
[Ubuntu](/docs/installation/ubuntu.md#manual-installation),
[macOS](/docs/installation/osx.md#manual-installation) and
[Nix](/docs/installation/nix.md#manual-installation).

A plain `uv sync` installs every package, the viewer, the models and the simulation. A few
libraries are left out, because each lacks a wheel on some platform or has a licence of its
own. They are extras of the application:

| Extra | Adds | Left out because |
|---|---|---|
| `cuda` | The GPU build of ONNX Runtime, mesh generation on the GPU | It needs Linux x86_64 with an NVIDIA GPU |
| `dds` | The DDS transport (CycloneDDS) | The default test group includes it except on [Linux arm64](/packages/dimos-core/docs/usage/transports/dds.md#linux-arm64), which needs a source build |
| `scene` | USD scenes | `usd-core` has no wheel for Linux ARM64 below Python 3.11 |
| `spot` | The SDK of the Boston Dynamics Spot | Only a Spot needs it |
| `yolo` | The YOLO detectors | Ultralytics is [AGPL-3.0](/docs/requirements.md#yolo-is-opt-in) |

```sh skip
uv sync --package app --extra cuda --inexact
```

- A later plain `uv sync` removes what an extra installed. Run the command of the extra
  again after it.
- An extra of one package is named with the package. `dimos-unitree[dds]` is the SDK of
  Unitree for DDS: `uv sync --package dimos-unitree --extra dds --inexact`.
- A checkout from before the packages still has `dimos/`, `dimos.egg-info` and `build/` in
  its root. Nothing reads them. Delete them. See
  [the workspace](/docs/development/packages.md#the-workspace).

## The packages

The workspace packages below are awaiting their first PyPI release.
The `dimos-unitree` 0.0.1 project on PyPI is a placeholder. For the single-package
release, `unitree` is an extra of `dimos` (`dimos[unitree]`).

To use `dimos.mapping`, run this from the root of a [checkout](#the-whole-system).
It adds `dimos-mapping`, including its dependencies `dimos-core` and `dimos-contracts`.
`--inexact` keeps other packages already in the environment.

```sh skip
uv sync --package dimos-mapping --inexact
```

- All packages share the `dimos` import namespace and one version number. Each pins its
  dependencies on other workspace packages to that version. The registry rejects mixed versions.
- A robot package includes the dependencies of its default blueprints. For example,
  `dimos-unitree` provides the Go2 driver and the `unitree-go2` blueprint.
- `dimos run` and `dimos list` know the blueprints of the packages that are installed.
- If a blueprint or function needs a missing package, the error shows how to add it.
  Here's what you see in a checkout with only `dimos-unitree` and its dependencies.

```
blueprint unitree-go2-agentic needs dimos-agents: uv sync --package dimos-agents --inexact
```

| Package | What it holds | Extras |
|---|---|---|
| `dimos-core` | Modules, streams, blueprints, transports, messages, recording and replay, the `dimos` command | `dds`, `webrtc`, `xacro`, `usd` |
| `dimos-contracts` | The Spec protocols and value types that the packages below share. They require it | |
| `dimos-visualization` | The 3D viewer (Rerun). Without it a robot runs headless | |
| `dimos-web` | The cockpit in the browser, the relay and the relay bridge | `webrtc` |
| `dimos-agents` | LLM agents, the MCP server, general skills, speech | `whisper`, `graph` |
| `dimos-models` | Vision language models, embeddings, segmentation, object detectors. Brings PyTorch | `yolo` |
| `dimos-perception` | Markers, tracking, localization in 3D, spatial memory | `apriltag`, `spatial-memory` |
| `dimos-mapping` | Voxel maps, cost maps, SLAM, relocalization | `mesh`, `tune` |
| `dimos-navigation` | Path planning, path following, exploration | `pgo`, `bench` |
| `dimos-astar` | The compiled A* search. `dimos-navigation` requires it | |
| `dimos-control` | The control loop: joint and base commands at a fixed rate | `onnx` |
| `dimos-manipulation` | Motion planning, inverse kinematics, grasping, pick and place | |
| `dimos-simulation` | MuJoCo worlds, simulated sensors, procedural scenes | `onnx` |
| `dimos-hardware` | Camera, lidar, IMU and controller drivers | `oak` |
| `dimos-teleop` | Teleoperation from a headset, a phone, a keyboard or over the internet | |
| `dimos-imitation` | Demonstration recording, datasets, policies | |
| `dimos-orchestration` | Runs a workflow file as a state machine over the modules | |
| `dimos-unitree` | The Unitree Go2 and G1 | `dds`, `onnx` |
| `dimos-arms` | xArm, Piper, OpenYAM, OpenArm, FR5 and the Damiao arms | `feetech` |
| `dimos-drone` | DJI drones over MAVLink | |
| `dimos-robots` | The Deep Robotics M20, the Galaxea R1 Pro, Alfred, the FlowBase | `onnx` |

What each package requires is in
[Python package boundaries](/docs/development/packages.md#the-packages).

### What a robot needs

In a checkout, `uv sync` installs all the packages below. For `unitree-g1` on the robot,
also add the [Unitree DDS SDK](#the-whole-system).
For dimOS 0.0.16.post1, use the [release extras](/docs/requirements.md#dependency-tiers).

| To run | Workspace packages and extras (not yet released on PyPI) |
|---|---|
| `unitree-go2`, on a robot or as a replay | `dimos-unitree` |
| `unitree-go2` with `--simulation` | `dimos-unitree[onnx]` |
| The same with the 3D viewer | `dimos-unitree` (with `onnx` for simulation), `dimos-visualization` |
| `unitree-go2-agentic` | `dimos-unitree`, `dimos-agents`, `dimos-models`, `dimos-perception[spatial-memory]` |
| `unitree-g1` on the robot | `dimos-unitree[dds]` |
| `unitree-g1` with `--simulation` | `dimos-unitree[onnx]`, `dimos-manipulation` |
| An arm, such as `coordinator-xarm7` | `dimos-arms` |
| `drone-basic` | `dimos-drone` |

- `unitree-go2` needs Python 3.11 or newer on Linux. Its mapper imports gtsam, which has no
  wheel for Python 3.10 there.
- `dimos-unitree` compiles `pyaudio` on Linux, which needs the headers of PortAudio:
  `sudo apt-get install portaudio19-dev`.
- An extra with ONNX Runtime, such as `onnx`, installs the CPU build. For an NVIDIA GPU
  install `onnxruntime-gpu` in its place. The two builds install the same files, so keep
  only one.
- The blueprints of the application, such as the `habitat-*` ones, come only with the whole
  system.

## An old `dimos` in the environment

`dimos` 0.0.16.post1 and the `dimos-*` packages install the same files. They cannot share an
environment. pip does not know that and installs both, and the files of the one installed
last win.

- `dimos-core` installed last: `import dimos` stops with an error that names the old package.
- The old `dimos` installed last: it replaced the file that holds that check, so the import
  works and old and new files are mixed. `pip list` shows both `dimos` and `dimos-core`.

Both need the same repair.

The clean fix is a new virtual environment. To repair the one you have, run `pip list`
first. Locate the matching wheel for each installed `dimos-*` package, including dependencies
such as `dimos-contracts`. If those wheels are in `./wheels` and the environment has core,
contracts and mapping installed, run:

```sh skip
pip uninstall dimos
pip install --no-index --find-links ./wheels --force-reinstall --no-deps dimos-core dimos-contracts dimos-mapping
```

Use your wheel directory and package list in the second command. Uninstalling the old
package deletes files shared with the new packages. Reinstalling their wheels restores them.

Do not run `pip install -U dimos`. No newer `dimos` exists.

## Native modules

Some modules run a program written in C++ or Rust, such as the lidar drivers and the local
planner. A package from PyPI holds the Python wrapper, not the program.

| Install | Where the program comes from |
|---|---|
| AppImage | It is in the image, already built |
| Checkout | Built from the checkout on first use |
| Released wheels | Built from a clone of the repository at the tag of the release, on first use |

The build needs git, the network and the build tools of the module, which is Nix for most.
See [native modules](/packages/dimos-core/docs/usage/native_modules.md#native-sources-in-pip-installations).

## Datasets

Recordings, robot models and model weights are not in the packages. `get_data` downloads a
dataset from a public bucket on first use and keeps it in `~/.cache/dimos/data`. This works
the same in a checkout and with the packages. It needs no git and no Git LFS. See
[large file management](/docs/development/large_file_management.md).

The AppImage is the exception. It reads only the data inside the image, which has no
recordings, and it downloads nothing. A replay needs the recording copied next to that
data first. See [what is inside](/packaging/appimage/README.md#what-is-inside).
