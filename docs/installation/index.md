# Installation

The guided `install.sh` script sets up a machine for dimOS. [What to install](/docs/installation/packages.md) compares it with the AppImage and the `dimos-*` packages.

It installs system dependencies, uv, Python, and dimOS into a project virtual environment (or a source checkout for contributors). Run it from a terminal:

```sh skip
curl -fsSL https://raw.githubusercontent.com/dimensionalOS/dimos/main/scripts/install.sh | bash
```

The installer asks for a mode and project directory, sets up system dependencies and uv, installs Python and dimOS, and verifies the CLI and native libraries. It can also configure LCM networking and run an optional replay check. Follow the printed activation instructions when it finishes.

| Platform | Installation path | Validation |
| --- | --- | --- |
| [Ubuntu 22.04/24.04/26.04](/docs/installation/ubuntu.md), x86_64/ARM64 | apt | CI tests both modes in headless containers |
| [macOS](/docs/installation/osx.md), Apple Silicon | Homebrew | CI paused; local testing needed |
| [NixOS / other Linux](/docs/installation/nix.md), including Arch | Nix | Not covered by installation CI |

Linux ARM64 excludes `scene` because `usd-core` has no wheel. CUDA extras require Linux x86_64; Jetson CUDA setup is not supported. Installation checks do not qualify robot hardware or GPU workloads.

## Choose a mode

- **Developer** clones `main` and installs the checkout with test and lint dependencies. This is the whole system as it is today. An existing checkout is reused without pulling or switching branches.
- **Library** installs dimOS 0.0.16.post1 from PyPI in a project virtual environment. It is the last release that was one package, `dimos`. The `dimos-*` packages that replace it are not on PyPI yet.

For a headless Unitree Go2 or G1 on Ubuntu 26.04, use **developer** mode until a fixed wheel ships. With dimOS 0.0.15 and `unitree-webrtc-connect` 2.2.0, importing the Unitree connection raises `PortAudioError` if no audio server is running. Follow the [headless Unitree installation instructions](/docs/installation/ubuntu.md#headless-unitree-on-ubuntu-2604).

Install a CPU library environment without prompts or replay:

```sh skip
curl -fsSL https://raw.githubusercontent.com/dimensionalOS/dimos/main/scripts/install.sh | bash -s -- \
  --mode library --project-dir ./dimos-app \
  --non-interactive --no-nix --no-cuda --no-sysctl --skip-tests
cd dimos-app
source .venv/bin/activate
uv run dimos --help
```

Use `--mode dev --project-dir ./dimos` for a source checkout.

`--extras` means something else in each mode:

| Mode | `--extras` selects | Default |
| --- | --- | --- |
| Library | Extras of the release, such as `base,unitree`. See [dependency tiers](/docs/requirements.md#dependency-tiers) | What you pick in the two menus. Without prompts, every item of both. `spot` and `unitree-dds` are in neither menu, so name them |
| Developer | Extras of the application: `cuda`, `dds`, `scene`, `spot`, `yolo`. Everything else is always installed. See [the whole system](/docs/installation/packages.md#the-whole-system) | `cuda` with an NVIDIA GPU on Linux x86_64, and `scene` where it has a wheel |

Developer mode still accepts the names of the release. Two of them add an SDK that stays optional in a checkout: `unitree-dds` installs `dimos-unitree[dds]`, and `leader-teleop` installs `dimos-arms[feetech]`. The others, such as `base,unitree`, add nothing there.

`--skip-tests` skips replay only (installation verification still runs). `--no-sysctl` skips network tuning and the locked-memory limit. These commands can install system packages on your host.

For all options:

```sh skip
curl -fsSL https://raw.githubusercontent.com/dimensionalOS/dimos/main/scripts/install.sh | bash -s -- --help
```
