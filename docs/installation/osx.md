# macOS installation

Install dimOS on Apple Silicon with macOS 15 or newer. The installer defaults to Python 3.12 for the library and 3.14 for a source checkout.

```sh skip
curl -fsSL https://raw.githubusercontent.com/dimensionalOS/dimos/main/scripts/install.sh | bash
```

Python 3.14 needs Drake 1.47 or newer, which only ships Apple Silicon wheels for macOS 15; that sets the minimum. Older macOS releases are not supported or validated.

The installer sets up Homebrew dependencies, uv, Python, and dimOS. Choose **dev** for a source checkout, or **library** for dimOS 0.0.16.post1 from PyPI. See [choose a mode](/docs/installation/index.md#choose-a-mode). Follow the printed activation command when it finishes.

Package and hardware support can differ from Linux. Check the [system requirements](/docs/requirements.md) before choosing a robot.

See [installer options](/docs/installation/index.md).

## First run without a robot

A checkout has what this needs. In library mode, choose the `unitree` extra. After activating your environment, run the Go2 navigation stack on recorded data:

```sh skip
dimos --replay run unitree-go2
```

You do not need a robot, GPU or ROS 2 installation. See [Run your first replay](/docs/quickstart.md#run-your-first-replay) for what to expect.

To run the same stack on a simulated Go2 in MuJoCo, use `dimos --simulation run unitree-go2`. Library mode needs the `sim` extra for it. See [Simulation](/docs/quickstart.md#simulation-mujoco).

## Transport note for macOS

LCM over UDP can be unreliable on macOS for large or high-rate replay workloads. The default transport is **Zenoh**. Use `--transport=lcm` if you need to force the legacy multicast path.

See the [Zenoh transport guide](/packages/dimos-core/docs/usage/transports/index.md#zenoh) for what the localhost-pinned default reaches and how to point it at a robot or the LAN.

## Manual installation

Use these steps if you need to install without the guided script.

<!-- TODO: Remove libjpeg-turbo when scripts/install.sh drops it. -->

```sh skip
# Install Homebrew first if it is not installed.
/bin/bash -c "$(curl -fsSL https://raw.githubusercontent.com/Homebrew/install/HEAD/install.sh)"
eval "$(/opt/homebrew/bin/brew shellenv)"
brew install gnu-sed gcc portaudio git-lfs libjpeg-turbo pre-commit libsndfile pkg-config
curl -LsSf https://astral.sh/uv/install.sh | sh
export PATH="$HOME/.local/bin:$PATH"
```

### Library environment

Use the newest Python that the latest release supports ("Requires: Python" on [PyPI](https://pypi.org/project/dimos/)); for 0.0.16 that is 3.12. The installer picks it the same way.

```sh skip
mkdir dimos-app && cd dimos-app
uv venv --python 3.12
source .venv/bin/activate
# dimOS 0.0.16.post1, the last release that was one package
uv pip install --torch-backend cpu 'dimos[base,unitree,sim,drone]'
uv run dimos --help
```

### Developer checkout

```sh skip
GIT_LFS_SKIP_SMUDGE=1 git clone https://github.com/dimensionalOS/dimos.git
cd dimos
uv sync --locked --python 3.14 --group tests --group lint
source .venv/bin/activate
uv run --no-sync dimos --help
```

Library mode selects CPU PyTorch wheels. On Linux x86_64 with a CUDA-capable GPU, use `--torch-backend cu128` for library mode. In developer mode, add the GPU inference dependencies with `uv sync --locked --inexact --package app --extra cuda`.

Developer installs use the locked PyTorch build. On Linux x86_64 it includes CUDA libraries and also supports CPU execution without an NVIDIA GPU. Leaving out `cuda` skips the optional CUDA libraries. It does not select a CPU-only PyTorch wheel. Use `uv run --no-sync` to use the installed environment. A plain `uv sync` removes what an extra installed, so run the command of the extra again after it. To drop `cuda` for good, run `uv sync --reinstall-package onnxruntime`: the GPU build of ONNX Runtime takes the files of the CPU build with it.
