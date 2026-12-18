# 8. Navigation, mapping and localization

Most checks run in MuJoCo or on replay data from LFS. Checks with a Livox Mid-360 need the lidar on the LAN. Native modules build with nix on first use, and the Cachix cache in [native modules](../../packages/dimos-core/docs/usage/native_modules.md) makes that fast. See the [navigation docs](../../packages/dimos-navigation/docs/capabilities/navigation/index.md).

## 8.1 Go2 3D navigation in MuJoCo

```bash
# The first start builds four native navigation modules and downloads the go2_sim model.
uv run dimos run go2-sim-nav
```

* Rerun shows the office and a voxel map that grows from the simulated Mid-360. The DimOS Viewer is the only window, no MuJoCo window opens.
* Drag in the 3D view until you look down into the room, because from the default camera the near wall hides the floor.
* Click a floor point a few meters away. A path appears and the robot walks there.

Expected result: the legged robot reaches the clicked goal without crossing walls, and no module crashes.

## 8.2 Go2 premap and relocalization

Needs the `mapping` extra. The first run downloads the `go2_hongkong_office` recording.

```bash
uv run dimos map global d1bb7de9a090b4053ba1ee4f36d776e4/go2_hongkong_office --pgo --export --export-cloud
uv run dimos --replay --replay-db d1bb7de9a090b4053ba1ee4f36d776e4/go2_hongkong_office run unitree-go2-map --map-file go2_hongkong_office
uv run dimos --replay --replay-db d1bb7de9a090b4053ba1ee4f36d776e4/go2_hongkong_office run unitree-go2
```

* `map global` opens Rerun with `world/pgo_map/pointcloud` and red lines in `world/pgo_map/pgo/loop_closures`. It writes `go2_hongkong_office.map.db` (the keyframe premap) and `go2_hongkong_office_map.db`, whose point cloud is the named map `--map-name` gives (`v1` by default, on its `map_v1_cloud` stream), to the current directory.
* The premap replay logs `relocalize: fix` and `PGO premap: attached`. `world/global_map` then contains the attached premap and live scan. `unitree-go2-map` saves the updated `.map.db` and backs up the previous copy next to it as `go2_hongkong_office.map.<timestamp>.db`.
* The PGO replay publishes a growing `pgo_keyframes` and adds loop edges to `pgo_loops` when the walk revisits an area, first after about 70 seconds, logging `Loop closure detected`. The viewer draws them under `world/pgo` as `keyframes`, `path` and red `loops`. That group is hidden by default, so click the eye icon on `pgo` under `3D` > `world` in the blueprint tree. The `world/pgo_keyframes` and `world/pgo_loops` entities hold only a transform.

Expected result: the premap exports, relocalization finds a fix, and PGO closes loops, without tracebacks.

## 8.3 Mid-360 relocalization in replay

The first run downloads the `go2_mid360_sf_office_outdoors_2026-05-29` recording and premap. Allow about 7 GB of free disk during the download and extraction. If the Rerun viewer closes while the data is downloading, rerun the command after the data is cached to inspect the map.

```bash
uv run dimos run relocalize-mid360 --map-file 83d7343f2f87bf6a13bc9be10aad4a8a/go2_mid360_sf_office_outdoors_2026-05-29_map.db
```

* In `relocalize-mid360`, `world/loaded_map` appears in Rerun once a fix lands, about 15 seconds after `Replay started`, and lies on top of the live `world/local_map`. Both are colored by height, so hide `loaded_map` with its eye icon under `world` > `world` in the blueprint tree to tell them apart, and double-click `local_map` there to move the camera to it.
* `world/global_map`, `world/lidar` and `world/region_bounds` are hidden by default. Click their eye icons in the same place to compare.
* The recording is 13 minutes long. After `Replay finished` the stack stays up until Ctrl+C.

Expected result: the blueprint logs `relocalize fix` followed by `placed, no further attempts`, without tracebacks.

## 8.5 Mid-360 driver and Point-LIO

```bash
# Replay a recorded capture, no sensor needed. The first command prints the pcap path.
uv run python -c "from dimos.utils.data import get_data; print(get_data('d4ceef532f63b72ec2860003451df19b/mid360_shake_stairs/mid360_shake_stairs.pcap'))"
DIMOS_MID360_PCAP=<pcap-path> uv run dimos run mid360-pointlio-replay
# Live sensor on the LAN.
uv run dimos run mid360-pointlio-voxels --lidar-ip <lidar-ip>
```

* Replay: Rerun draws only the current scan, no map accumulates. The capture walks down about 7 m of stairs, so the scan sinks below the ground grid. It lasts two minutes and ends with the log line `packet source ended`. The stack then stays up idle until Ctrl+C.
* Live: carry the sensor around the room.

Expected result: in replay the scan follows the moving sensor while walls and stairs stay in place. Live, the log shows `mid360 configured and streaming` and `world/global_map` grows without smearing or drifting.

## 8.6 Go2 path following controllers

Needs a Go2 with 5 m of clear floor ahead of it.

```bash
uv run dimos run unitree-go2-rpp-benchmark --out-dir /tmp/rpp-benchmark
uv run python -m dimos.control.benchmarking.score /tmp/rpp-benchmark
uv run dimos run unitree-go2-hol-path-controller
```

* Benchmark: focus the Keyboard Teleop window, aim the robot at the clear floor with WASD and press ENTER. The robot walks a 5 m straight line and stops. Backspace ends the session.
* Holonomic controller: click a point in the Rerun 3D view. The robot walks to it and stops.

Expected result: each benchmark run logs `goal+stop (arrived=True, ...)`, the scorer writes `go2_benchmark_scores.json` and two plots into `/tmp/rpp-benchmark`, and the holonomic controller reaches the clicked point.

## 8.7 Habitat simulation

Needs Linux x86_64 with an NVIDIA driver that provides EGL, and nix with flakes. See [Habitat](../../packages/dimos-navigation/docs/capabilities/navigation/habitat.md).

```bash
# One-time build, 5 to 10 minutes and about 3.5 GB.
(cd packages/dimos-simulation/python/dimos/simulation/habitat/nix && nix develop path:. -c ./install.sh)
uv run dimos run habitat-nav
```

* Click the Keyboard Teleop panel in the viewer's corner so its border turns green, then drive with WASD. The scan and the voxel map grow.
* Click on the blue planner surface to set a goal.

Expected result: the camera panels show a house interior, and after the click the robot drives along a path to the clicked point.
