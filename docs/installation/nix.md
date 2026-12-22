# Nix installation

Use the official installer with `--use-nix` to set up a Nix development shell. In a source checkout, that shell is the whole environment: Nix builds every Python package from `uv.lock`, and dimos is imported from the checkout, so edits apply without a rebuild.

```sh skip
curl -fsSL https://raw.githubusercontent.com/dimensionalOS/dimos/main/scripts/install.sh | bash -s -- --use-nix --mode dev --project-dir ./dimos
cd dimos
nix develop
```

The installer offers to install Nix if needed and enables flakes for a new installation. It also works with an existing Nix installation that has flakes disabled, but running `nix develop` yourself afterwards needs `nix-command` and `flakes` enabled. Choose library mode to install dimOS 0.0.16.post1 from PyPI instead. The installer downloads the flake files into that project and writes a `.python-version` file that selects the shell's Python.

Nix is an option for Arch Linux and other distributions whose package managers the installer does not handle. The Nix CI workflow runs this installer on Linux x86_64, Linux arm64 and macOS. Native Arch dependency installation through pacman is not implemented.

On Ubuntu, prefer the [system-package path](/docs/installation/ubuntu.md), which is tested in CI. Nix libraries can conflict with PyPI wheels on Ubuntu 22.04.

See [installer options](/docs/installation/index.md) and the [DDS guide](/packages/dimos-core/docs/usage/transports/dds.md) for specialized setup.

## Manual installation

Install Nix and enable `nix-command` and `flakes` first. From a source checkout:

```sh skip
GIT_LFS_SKIP_SMUDGE=1 git clone https://github.com/dimensionalOS/dimos.git
cd dimos
nix develop
dimos --help
```

The shell has the application on CPU, plus the `tests` and `lint` groups. Other Nix shells: `nix develop .#core` (`dimos-core` alone) and `nix develop .#sim` (the Go2 with its MuJoCo simulation).

For a library environment, download the shell definition instead of cloning. The shell provides the Python version named in `.python-version`.

Use the newest Python that the latest release supports ("Requires: Python" on [PyPI](https://pypi.org/project/dimos/)); for 0.0.16 that is 3.12. The installer picks it the same way.

```sh skip
mkdir dimos-app && cd dimos-app
curl -fsSLO https://raw.githubusercontent.com/dimensionalOS/dimos/main/flake.nix
curl -fsSLO https://raw.githubusercontent.com/dimensionalOS/dimos/main/flake.lock
echo 3.12 > .python-version
git init
git add flake.nix flake.lock .python-version
nix develop
export UV_PYTHON_PREFERENCE=only-system UV_PYTHON_DOWNLOADS=never
uv venv --python "$(command -v python3)"
source .venv/bin/activate
# dimOS 0.0.16.post1, the last release that was one package
uv pip install --torch-backend cpu 'dimos[base,unitree,sim,drone]'
uv run dimos --help
```

If uv is missing, install it with `curl -LsSf https://astral.sh/uv/install.sh | sh` and add `$HOME/.local/bin` to PATH. Always enter `nix develop` before activating the library environment. Nix supplies Python and native libraries; uv manages the library project's Python packages.

The developer shell uses the locked PyTorch build. On Linux x86_64 it includes CUDA libraries and also supports CPU execution without an NVIDIA GPU.
