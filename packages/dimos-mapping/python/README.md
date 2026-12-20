# dimos-mapping

Maps for [DimOS](https://github.com/dimensionalOS/dimos), the agentic operating system for
generalist robotics. It turns lidar and depth clouds into voxel maps, occupancy grids and
cost maps, estimates where the robot is (SLAM), and finds it again in a map from an earlier
run. `dimos map` works on the maps of a recording.

The `dimos-*` packages share the `dimos` import namespace and one version number. This one
needs `dimos-core` and `dimos-contracts`.

- `dimos-mapping[mesh]` adds PyTorch and Warp for the live mesh of `MeshModule`.
- `dimos-mapping[tune]` adds Optuna, to tune the relocalization.
- The native modules `DimSlam` and `RayTracingVoxelMap`, and the Python extension behind
  `dimos.mapping.ray_tracing.voxel_map`, are Rust programs. A wheel holds none of them.

See the [documentation](https://docs.dimensional.org/) to get started.
