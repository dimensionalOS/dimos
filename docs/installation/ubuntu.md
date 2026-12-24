# Ubuntu installation

Use the official installer on Ubuntu 22.04/24.04/26.04, on x86_64 or ARM64:

```sh skip
curl -fsSL https://raw.githubusercontent.com/dimensionalOS/dimos/main/scripts/install.sh | bash
```

Choose system packages for the CI-tested path. The installer sets up apt dependencies, uv, Python, and dimOS, then verifies the CLI and native libraries.

Choose **dev** for a source checkout, or **library** for dimOS 0.0.16.post1 from PyPI. See [choose a mode](/docs/installation/index.md#choose-a-mode). For example:

```sh skip
curl -fsSL https://raw.githubusercontent.com/dimensionalOS/dimos/main/scripts/install.sh | bash -s -- --mode dev --no-nix --project-dir ./dimos
cd dimos
source .venv/bin/activate
```

An existing checkout is reused without pulling or switching branches. Developer mode includes test and lint dependencies; see [testing](/docs/development/testing.md) for additional groups.

CI tests both modes in headless Ubuntu 22.04/24.04/26.04 containers on x86_64 and ARM64. Linux ARM64 excludes the unsupported `scene` extra. Jetson CUDA setup is not supported.

See [installer options](/docs/installation/index.md).

## Headless Unitree on Ubuntu 26.04

Until a fixed wheel ships, install from a developer checkout that includes the [headless Unitree fix](https://github.com/dimensionalOS/dimos/pull/5358). If your clone predates the fix, `git fetch origin pull/5358/head` followed by `git switch --detach FETCH_HEAD` selects the PR revision. Run the installer from the checkout root.

```sh skip
bash scripts/install.sh --mode dev --project-dir . --no-nix
```

## Headless DimSim

From a developer checkout, install the host libraries for DimSim's pinned Chromium and prepare the simulator:

```sh skip
bin/dimsim-prepare --with-deps
```

Playwright may request sudo to install Ubuntu packages. On a provisioned machine, `bin/dimsim-prepare` checks that the headless browser starts and builds the frontend.

## Manual installation

Use these steps if you need to install without the guided script.

<!-- TODO: Remove libturbojpeg0-dev when scripts/install.sh drops it. -->

```sh skip
sudo apt-get update
sudo apt-get install -y ca-certificates curl git g++ portaudio19-dev git-lfs libturbojpeg0-dev pre-commit libgl1 libegl1 libglib2.0-0 libsndfile1 libusb-1.0-0 libgfortran5 pkg-config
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
