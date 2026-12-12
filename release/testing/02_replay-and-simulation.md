# 2. Replay and simulation

These checks do not require a physical robot. Prepare the replay datasets and MuJoCo dependencies for the blueprints below. Run each command separately, stopping the previous blueprint before starting the next.

## 2.1 Replay mode (no hardware)

```bash
uv run dimos --replay run unitree-go2
uv run dimos --replay --replay-db e66f5472e72f370446d8dcd802f70f3c/go2_bigoffice run unitree-go2-memory
```

Expected result: each blueprint starts, processes the replay data, and displays it in the configured viewer without tracebacks.

## 2.2 MuJoCo simulation

The first runs download missing MuJoCo scenes and models from the DimOS data bucket, including the Unitree meshes in the `mujoco_menagerie` archive. Allow the downloads to finish before checking the viewers.

```bash
uv run dimos --simulation run unitree-go2
uv run dimos --simulation run unitree-go2-agentic
uv run dimos --simulation run unitree-g1
```

* With `unitree-go2` running, click a visible point on the mapped floor in the Rerun 3D view. Clicking empty background/grid space only selects the view and sends no goal. The robot walks to the selected point, and the planner logs `arrived=True`.

Expected result: each blueprint starts its simulated robot in the office scene without requiring a hardware connection. The agentic blueprint also starts its agent using the configured credentials.

## 2.3 DimSim browser simulation

Needs network access on the first run, which fetches Deno and a headless Chromium and builds the frontend. See [DimSim getting started](../../misc/DimSim/docs/getting-started.md).

LCM also needs the host's multicast and socket-buffer setup. If it was skipped during installation, the launch command prompts to apply the required changes with `sudo`. Arrange administrator access first. Declining required setup exits before the simulation starts.

```bash
git lfs pull --include="misc/DimSim/**"
bin/dimsim-prepare
# DimSim speaks LCM only, so the whole stack runs on LCM.
uv run dimos --simulation dimsim --transport lcm run unitree-go2
# In another terminal:
uv run dimos --transport lcm topic echo /odom
```

* Rerun shows the camera image rendered by the browser and the map of the apartment scene built from the lidar. The raw lidar entity is hidden by default.
* Click a visible point on the mapped floor in the 3D view. The robot drives there and the `/odom` poses change. Empty background/grid space does not send a goal.

Expected result: the stack runs with no robot connected and the simulated robot reaches the clicked point.

## 2.4 Recording and playback

```bash
# Ctrl+C after about 30 seconds. The "Recording to ..." log line names the file.
uv run dimos --record --simulation run unitree-go2
uv run dimos mem summary recordings/<run-id>/memory.db
uv run dimos mem rerun recordings/<run-id>/memory.db
uv run dimos --replay-db recordings/<run-id>/memory.db run replay
uv run dimos --replay --replay-db recordings/<run-id>/memory.db run unitree-go2
```

Expected result: the summary lists one row per stream, including `lidar`, `odom` and `color_image`. `mem rerun` opens the recording in Rerun. The `replay` blueprint plays every recorded stream back, and `unitree-go2` runs on the recording instead of a robot connection.

`mem rerun` writes `recordings/<run-id>/memory.rrd` alongside the source on each run and opens the stock "Rerun Viewer", separate from the DimOS Viewer. The command returns after conversion, leaving the viewer open. Close that window by hand before starting the next blueprint. Ctrl+C and `dimos stop` do not close it after the command has returned. The generated `.rrd` remains on disk and can be removed after closing the viewer. Keep `memory.db` for the replay checks.
