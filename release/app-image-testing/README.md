# AppImage testing by an agent

These are instructions for a coding agent. The agent installs a built DimOS AppImage on a fresh Ubuntu 26.04 VM and runs the checks below against the installed image. The checks are the [release testing plan](../testing/README.md), converted to what an agent can do on a VM without a robot and without a GPU.

The purpose is to find regressions. A run on an image that has not changed must report no faults. So every check says exactly what counts as a pass, and every problem that is already known is written next to its check.

## What you are given

- The path of the image, `dimos-<version>-x86_64.AppImage`, with its `.sha256` file next to it.
- This checkout. Run host commands from its root. Its `data/` folder has the recordings of [2.0](02_replay-and-simulation.md#20-supplying-recordings).
- The VM helper `release/app-image-testing/vm/vm.sh` and the base VM that it builds, see [The VM](#the-vm).
- For chapter 11 only: `.env` in the checkout root with `OPENAI_API_KEY`.

## Rules

1. **Test, do not fix.** Change nothing in the image and no tracked file of the checkout. Report what you see. Screenshots that `vm.sh shot` writes under `release/app-image-testing/vm/cache/` and recordings that 2.0 pulls into `data/` are fine.
2. **Follow the steps as written.** Do not replace a command with another one that "should do the same". If a step cannot be done as written, the verdict is `FAIL` and the report says which step.
3. **Only the Pass list decides.** Warnings, slow starts and log noise that the Pass list does not mention are not failures. Note them under "Observations" in the report if they look new.
4. **Known issues are not failures.** Each check lists them with the text to look for. When one occurs the verdict is still `PASS`. A few known issues are said to happen every time, for example in 3.7. If the output of a step shows that such a one is absent, say so under "Observations": it may have been fixed. Do not search the logs for the others.
5. **Retry once.** When a check fails, clean up (see [Between checks](#between-checks)), then repeat the whole check once. If the second try passes, the verdict is `PASS (retried)` and the report gives the first failure. Only two failures in a row are a `FAIL`. The install check 6.1 cannot be repeated on the same clone. If it fails, delete the clone, do the setup again with a new one and repeat 6.1 there, once.
6. **Keep the evidence of a `FAIL`:** the command, its output, the last 50 log lines (`dimos log -n 50`) and a screenshot when a window is involved.
7. **Do not test what is not listed.** [Not converted](#not-converted) says why the other release checks are left out.
8. **One check at a time, in the order of the checklist.** Only one DimOS instance can run in the VM.

## The VM

The checks run in VirtualBox, in a clone of a base VM. `vm.sh build` makes the base VM. It is needed once per host, takes about 30 minutes and asks nothing.

```bash
# host
release/app-image-testing/vm/vm.sh build
```

The host needs:

- Linux on x86-64 with VirtualBox 7.2 and its Python bindings. `build` stops when `/usr/bin/python3` cannot import `vboxapi`.
- 8 CPU threads and 16 GB of free memory for each running VM.
- Disk space in VirtualBox's default machine folder: 15 GB for the base VM and up to 40 GB for each clone. `VBoxManage list systemproperties | grep "machine folder"` prints the folder.
- 7 GB for the ISO in `release/app-image-testing/vm/cache/`, and network during `build`.

`build` does this:

1. It downloads the newest Ubuntu Desktop 26.04 ISO from `releases.ubuntu.com` and checks it against Ubuntu's SHA-256 list.
2. It makes the VM `dimos-appimage-base`: 8 CPUs, 16 GB of memory, a 100 GB disk that grows as it is used, EFI, a 1280x800 screen, no 3D acceleration.
3. It installs Ubuntu unattended: the installer's "extended selection", US English, an 8 GB swap file, the user `tester` with the password `tester`.
4. It adds what the helper needs and nothing else: the OpenSSH server with a new key, and sudo without a password.
5. It installs all apt and snap updates.
6. It logs in to the desktop once, powers the VM off and takes the snapshot `golden`.

Every clone is a linked clone of `golden`. A clone is up in under a minute and never changes the base VM. To build the base VM again, for example to get newer updates, delete every clone, run `VBoxManage unregistervm dimos-appimage-base --delete` and then `build`.

The base VM belongs to the host and its SSH key is in `release/app-image-testing/vm/cache/ssh/`. A second checkout on the same host needs a copy of that folder.

`release/app-image-testing/vm/vm.sh` without arguments lists its commands.

## Setup

About 5 minutes. `ait` is the name of the clone. Use another name when `vm.sh list` shows that it is taken. Then put that name in place of `ait` in every `vm.sh` command: it is the word after `new`, `copy`, `gui`, `ssh`, `shot`, `mouse`, `keys`, `login` and `rm`. Nothing changes inside the VM: the tools folder stays `~/ait` and the units stay `ait-...`. Shell state is lost between your tool calls, so set the variables again in each call.

```bash
# host
VM=release/app-image-testing/vm/vm.sh
IMAGE=/path/to/dimos-<version>-x86_64.AppImage

# A fresh clone. Each running clone takes 16 GB of memory and keeps 8 host threads busy.
$VM new ait

# The image, its checksum, the installer and the test tools. The copy takes about 3 minutes.
$VM copy ait "$IMAGE" "$IMAGE.sha256" packaging/appimage/install.sh .
# The last word is the folder ~/ait in the VM. It stays "ait" for every clone name.
$VM copy ait release/app-image-testing/tools ait
```

If `new` says that there is no base VM yet, build it first, see [The VM](#the-vm).

Then do [6.1](06_installation.md#61-install-on-a-fresh-machine). It cuts the network, installs the image and logs in to the desktop. Every other check needs it.

Do not change the screen size of the clone. Some checks click at positions of the 1280x800 screen.

## How to run the commands

A code block that starts with `# host` runs on the host, from the checkout root.

A code block that starts with `# vm` runs inside the VM. Send it through the helper like this. `gui` gives the block the display of the desktop session. Before the login of 6.1 there is no desktop yet and the same call works as a plain shell.

```bash
# host
release/app-image-testing/vm/vm.sh gui ait bash -s <<'EOF'
cd ~/work
dimos status
EOF
```

The rules for `# vm` blocks:

- Each block is a new shell. It starts in the home folder. Shell variables of an earlier block are gone.
- A block inside a numbered step is indented in the file. Remove that indentation before you send it.
- `dimos` is `/usr/local/bin/dimos`, the installed image. The image's Python is `dimos bundle-exec python3`. The test tools are in `~/ait`.
- A block that replays a recording starts with `export DIMOS_DATA_DIR=~/dimos-data`, the folder that [2.0](02_replay-and-simulation.md#20-supplying-recordings) makes. Every other block reads the image's own data.
- **Start blueprints with `--daemon` and send the output to a file.** `dimos ... run <blueprint> --daemon > start.log 2>&1` returns when every module has started. Exit code 0 means it runs. Never pipe that command (`| tail`, `| tee`): the pipe stays open until the blueprint stops and the call hangs.
- **Never start a background process with `&`.** The SSH call hangs until that process exits. Where a check needs a program to keep running, it uses `systemd-run --user`.
- Most steps name how long to wait. Where a step names no limit, it is 2 minutes. Give your tool call a timeout that is a minute longer. If your tools cut a call short before that, run the block in the background and wait for it. No step needs more than 10 minutes. When the wait is over and the command has not returned, the step failed.
- `pkill -f foo` also matches the shell that runs it. The blocks write `pkill -f '[f]oo'`.

To look at the screen, take a screenshot on the host and read the PNG:

```bash
# host
release/app-image-testing/vm/vm.sh shot ait
```

## Between checks

Every check starts with nothing running and ends with nothing running. Where a check has a Cleanup block, run it after the check, also when the last step has already stopped the blueprint. Then `dimos stop` prints `No running DimOS instance` and exits with 1, which is fine.

Run this block after a failed check, and whenever you are not sure that the last check cleaned up:

```bash
# vm
dimos stop
systemctl --user stop ait-firefox ait-echo ait-bridge ait-host 2> /dev/null
pkill -f '[f]irefox'
pkill -f 'rerun_cli/[r]erun'
sleep 3
dimos status
echo "left: $(pgrep -f '^/opt/dimos/[0-9]' | wc -l)"
```

It must end with `No running DimOS instance` and `left: 0`. `left:` counts the processes whose program is inside the image. If `left:` is not 0 after a failed check, run `pkill -f '^/opt/dimos/[0-9]'` and say so in the report.

## What the VM changes

The VM has no GPU. Everything is rendered on the CPU. This is why the checks differ from the release plan:

- **The viewer makes the MuJoCo Go2 simulation slow.** With the DimOS Viewer open, `dimos --simulation run unitree-go2` runs at about a tenth of real time and navigation goals time out. Checks where that robot must move use `--viewer none`, which also turns its MuJoCo window off. Checks that need its viewer do not ask the robot to move. The G1 simulation and `go2-sim-nav` are not slowed by the viewer.
- **Starts vary a lot.** A start takes 15 to 40 seconds. On a busy host, the first `dimos run` after the install and the first start with the viewer took 2 to 3 minutes. The wait limits in the steps cover both.
- **Clicks are replaced by calls.** A click on the map in the viewer becomes an RPC or a skill call. The viewer is checked by its log lines and a screenshot.
- **Recordings are not in the image.** The replay checks use recordings that the host copies in, see [2.0](02_replay-and-simulation.md#20-supplying-recordings).

The clone always shows a load average of 8 and eight root processes `sh -c "while :; do :; done"`. `vm.sh` starts them to keep the VM from freezing when idle. They run at idle priority.

These lines are in the log of almost every run and are never a failure:

- `Shadowed render took ... ms of the 50 ms frame budget; disabling shadows`
- `libEGL warning: egl: failed to create dri2 screen`
- `graphviz not found, skipping blueprint graph`
- `System configuration changes are recommended/required` on the first run, followed by `System configuration completed.` DimOS raises the locked-memory limit with sudo.
- `X Error of failed request:  GLXBadDrawable`, and in some runs `MuJoCo process did not stop gracefully, killing`, when a simulation that has a MuJoCo window is stopped. The MuJoCo process crashes when its window goes away. `dimos stop` still succeeds. [6.9](06_installation.md#69-nothing-crashed) counts these crashes at the end.

## Report

End the run with this table. One row per check, in the order of the checklist.

```text
Image: <file name>  sha256: <first 12 digits>  version: <readlink /opt/dimos/current>
Plan: <git log -1 --format=%h -- release/app-image-testing>, and "modified" if `git status --short release/app-image-testing` prints anything
VM: <clone name>, <lsb_release -ds>, <date on the host>

| Check | Verdict | Note |
|---|---|---|
| 6.1 | PASS | |
| 2.2 | PASS (retried) | first try: step 1 did not return in 540 s |
| 8.1 | FAIL | step 3: no "RESULT arrived" line. Evidence below. |
| 11.1 | NOT RUN | no OPENAI_API_KEY |

Faults: <number of FAIL rows>
Observations: <things that looked new and are not covered by a Pass list, or "none">
```

Verdicts: `PASS`, `PASS (retried)`, `FAIL`, `NOT RUN` with the reason.

After the table, give the evidence of each `FAIL`. Then delete the clone, unless there is a `FAIL` that someone may want to look at:

```bash
# host
release/app-image-testing/vm/vm.sh rm ait
```

## Checklist

46 checks, in this order. The times in the table are upper estimates and add up to 2 hours and a quarter. A whole run takes an agent 65 to 75 minutes. Chapter 6 comes first and its last two checks come last. Chapter 11 is the only one with the network on.

| Check | What | Minutes |
|---|---|---|
| [6.1](06_installation.md#61-install-on-a-fresh-machine) | Install on a fresh machine | 5 |
| [6.2](06_installation.md#62-the-command-line-starts) | The command line starts | 1 |
| [6.3](06_installation.md#63-a-second-install-of-the-same-version-is-refused) | A second install of the same version is refused | 1 |
| [6.4](06_installation.md#64-the-libraries-load-on-this-machine) | The libraries load on this machine | 3 |
| [6.5](06_installation.md#65-the-images-environment-and-command-links) | The image's environment and command links | 1 |
| [6.6](06_installation.md#66-dimos-as-a-service) | DimOS as a service | 2 |
| [6.7](06_installation.md#67-running-the-image-file-without-installing-it) | Running the image file without installing it | 2 |
| [2.0](02_replay-and-simulation.md#20-supplying-recordings) | Supplying recordings | 4 |
| [2.1](02_replay-and-simulation.md#21-replay-mode-no-hardware) | Replay mode (no hardware) | 5 |
| [2.2](02_replay-and-simulation.md#22-mujoco-simulation) | MuJoCo simulation | 12 |
| [2.4](02_replay-and-simulation.md#24-recording-and-playback) | Recording and playback | 8 |
| [3.1](03_manipulation.md#31-motion-planning-in-viser) | Motion planning in Viser | 1 |
| [3.2a](03_manipulation.md#32a-keyboard-teleop-of-the-mock-xarm7) | Keyboard teleop of the mock xArm7 | 2 |
| [3.2b](03_manipulation.md#32b-the-other-arms-on-mock-hardware) | The other arms on mock hardware | 7 |
| [3.5](03_manipulation.md#35-webxr-teleop-page) | WebXR teleop page | 1 |
| [3.7](03_manipulation.md#37-r1-pro-planar-base-planning) | R1 Pro planar-base planning | 1 |
| [5.13](03_manipulation.md#513-cold-cache-arm-startup) | Cold-cache arm startup | 1 |
| [4.1](04_web.md#41-cockpit) | Cockpit | 3 |
| [4.1b](04_web.md#41b-local-relay-on-a-blueprint-without-a-cockpit) | Local relay on a blueprint without a cockpit | 2 |
| [5.0](05_cli-and-api.md#50-command-line-basics) | Command line basics | 1 |
| [5.1](05_cli-and-api.md#51-daemon-lifecycle) | Daemon lifecycle | 4 |
| [5.2](05_cli-and-api.md#52-mcp-cli) | MCP CLI | 4 |
| [5.3](05_cli-and-api.md#53-python-api) | Python API | 4 |
| [5.4](05_cli-and-api.md#54-dimos-shell) | dimos shell | 3 |
| [5.5](05_cli-and-api.md#55-module-configuration) | Module configuration | 2 |
| [5.6](05_cli-and-api.md#56-transports-and-topics) | Transports and topics | 4 |
| [5.7](05_cli-and-api.md#57-dtop) | dtop | 2 |
| [5.8](05_cli-and-api.md#58-rerun-viewer-modes) | Rerun viewer modes | 5 |
| [5.9](05_cli-and-api.md#59-blueprint-graph-and-docs-site) | Blueprint graph and docs site | 1 |
| [5.10](05_cli-and-api.md#510-host-daemon) | Host daemon | 1 |
| [7.a](07_agents.md#7a-the-shipped-models-run-offline) | The shipped models run offline | 2 |
| [7.5](07_agents.md#75-object-detection-in-replay) | Object detection in replay | 3 |
| [7.7](07_agents.md#77-apriltag-sheet) | AprilTag sheet | 1 |
| [7.8](07_agents.md#78-agent-evals) | Agent evals | 1 |
| [8.1](08_navigation.md#81-go2-3d-navigation-in-mujoco) | Go2 3D navigation in MuJoCo | 3 |
| [8.2](08_navigation.md#82-go2-premap-and-relocalization) | Go2 premap and relocalization | 9 |
| [8.5](08_navigation.md#85-mid-360-driver-and-point-lio) | Mid-360 driver and Point-LIO | 4 |
| [10.1](10_robots.md#101-g1-in-simulation) | G1 in simulation | 1 |
| [10.2a](10_robots.md#102a-g1-whole-body-control-in-mujoco) | G1 whole-body control in MuJoCo | 2 |
| [10.2b](10_robots.md#102b-g1-arm-teleop-blueprint) | G1 arm teleop blueprint | 1 |
| [10.4](10_robots.md#104-multiple-go2s) | Multiple Go2s | 4 |
| [10.5](10_robots.md#105-go2-over-dds-on-the-jetson) | Go2 over DDS on the Jetson | 1 |
| [11.1](11_online.md#111-the-agent-answers-and-speaks) | The agent answers and speaks | 4 |
| [11.2](11_online.md#112-the-agent-moves-the-robot) | The agent moves the robot | 4 |
| [6.8](06_installation.md#68-nothing-was-written-into-the-image) | Nothing was written into the image | 1 |
| [6.9](06_installation.md#69-nothing-crashed) | Nothing crashed | 1 |

Each chapter ends with a "Left out" section: the release checks of that chapter that are not converted, with the reason.

## Not converted

What the release plan has and this plan does not, by reason. The chapters have the details.

| Reason | Release checks |
|---|---|
| Needs a checkout (tests, type checking, docs, examples, `uv pip install`) | 1.1, 1.2, 5.9 (pinned as a refusal), 5.11, 5.12 |
| Needs a robot, an arm, a lidar, a camera or a Jetson | 3.8, 3.9, 4.5, 7.7 (calibration and markers), 7.11, 8.5 (live part), 8.6, 9.1 to 9.12, 10.3, 10.5 (hardware part), 10.6 |
| Needs a headset | 3.5 (the page is checked), 3.6, 10.2 (arm teleop: the start is checked) |
| Needs a CUDA GPU | 3.3, 3.4, 7.6, 7.9 |
| Not in the image: DimSim, Habitat, Ultralytics, Ollama, scene packages | 2.3, 7.1 (local models), 7.3, 7.4, 7.8 (DimSim suite), 7.10, 8.7 |
| Needs an account, a key other than OpenAI's, Docker or a microphone | 4.2, 4.3, 4.4, 5.14 |
| Depends on the wording of an LLM | 7.2 |
| Too heavy for the VM (7 GB of data, 13 minutes) | 8.3 |
| Another platform | 6.2 (macOS), 6.3 (Nix builds) |
| The blueprint is gone | 10.1 (agent part): `unitree-g1-agentic-sim` is not in `dimos list` |

Checks of this plan that the release plan does not have: 2.0, 4.1b, 5.0, 6.2 to 6.9 and 7.a.

## Baseline

These instructions were written against this image, and a run on it reports no faults:

- `dimos-0.0.16-x86_64.AppImage`, sha256 `af6af802ec2552ec3e15b8435d6fcb4b75ee6f189b58886c6e21f71f462e397a`, built on 2026-11-28 from commit `e924ed1ef8`.
- A clone of the base VM that `vm.sh build` made on 2026-11-29 from `ubuntu-26.04.1-desktop-amd64.iso`, in VirtualBox 7.2.20 on a host with kernel 7.0: 8 CPUs, 16 GB, no GPU.

Numbers that the Pass lists call "baseline" or "measured", and the "It took" times, are from that image on a VM that was installed by hand with the same packages and settings, mostly while three other clones kept the host busy. On a quiet host everything is faster and the message counts are higher. They tell you roughly what is normal. Only the limits in the Pass lists decide, and a number outside a "measured" range is not worth a note.

### What is wrong in the baseline

These are faults of DimOS or of the release plan that the conversion found. Each is written as a known issue next to its check, so a run does not report it again. When one is fixed, change the check.

| Where | What |
|---|---|
| [6.9](06_installation.md#69-nothing-crashed) | When a Go2 simulation with a MuJoCo window is stopped (2.2, 5.8, 10.4), the MuJoCo process ends with `GLXBadDrawable`, is sometimes killed (`MuJoCo process did not stop gracefully, killing`) and in about half of the stops crashes: a jump to an address without code, or a general protection fault in `libglfw.so`. `dimos stop` still reports success. |
| [3.7](03_manipulation.md#37-r1-pro-planar-base-planning) | The R1 Pro base drive at full speed is aborted every time (`base is 0.5.. m ... off the trajectory`). The base task asks for more than the 1.0 m/s limit and the command is refused. The check drives at half speed. |
| [5.6](05_cli-and-api.md#56-transports-and-topics) | `dimos topic send` loses messages. It publishes and closes at once. 3 to 12 of 20 sends arrive. |
| [5.8](05_cli-and-api.md#58-rerun-viewer-modes) | `dimos stop` takes 30 s and ends with SIGKILL while the browser that `rerun-open web` opened is still open. The saved `.rrd` has no footer. |
| [5.10](05_cli-and-api.md#510-host-daemon) | `dimos host doctor` on an image warns `not a commit: <version>` and speaks of "this checkout". |
| [7.5](07_agents.md#75-object-detection-in-replay) | `/detected_pointcloud_0` stays empty on the VM, while `/detected_image_0` has messages. On a host with a GPU it has them. |
| [8.5](08_navigation.md#85-mid-360-driver-and-point-lio) | `--viewer none` has no effect on `mid360-pointlio-replay`. |
| [10.1](10_robots.md#101-g1-in-simulation) | The release plan and `AGENTS.md` name `unitree-g1-agentic-sim`, which does not exist. |
| [10.2a](10_robots.md#102a-g1-whole-body-control-in-mujoco) | `--scene-package office` of the release plan does not work on the image: it ships no scene packages. Every G1 simulation logs 236 lines `Relative asset not found ... meshes/<name>.STL`. |
| [10.2b](10_robots.md#102b-g1-arm-teleop-blueprint) | In `unitree-g1-teleop` the simulated G1 lies on the floor after most starts. |
| [10.2b](10_robots.md#102b-g1-arm-teleop-blueprint) | Stopping `unitree-g1-teleop` can log `Unhandled error in async task on G1CollectionRecorder._loop: ProgrammingError: Cannot operate on a closed database.` |
| [10.5](10_robots.md#105-go2-over-dds-on-the-jetson) | The viewer cannot decode the H.264 camera stream of the recording: the image has no FFmpeg. |
| [3.1](03_manipulation.md#31-motion-planning-in-viser) | The release plan starts the arm blueprints "without an arm address". They now need `--choice arm=mock`. |
| Seen once in 57 starts | `Stream type warm-up failed type=PointCloud2` with `AttributeError: partially initialized module 'torch' has no attribute 'Tensor'` at a start of the agentic blueprint. The start succeeded. |
| Chapter 3, left out | `xarm-grasp` without a GPU starts with exit 0 and then stays `not ready` for ever, with no error in the log. |
