# dimos-navigation

Navigation for [DimOS](https://github.com/dimensionalOS/dimos), the agentic operating system
for generalist robotics. It plans a path across a cost map or a 3D voxel map, follows it,
replans around new obstacles, explores unknown space and patrols a known one. `dimos
nav-bench` measures a navigation stack in simulated worlds.

The `dimos-*` packages share the `dimos` import namespace and one version number. This one
needs `dimos-core`, `dimos-contracts`, `dimos-mapping` and `dimos-astar`, the compiled A*
search.

- `dimos-navigation[pgo]` adds GTSAM for the loop closure of `PGOVoxelMapper`. It has no
  wheel for Python 3.10 on Linux.
- `dimos-navigation[bench]` adds MuJoCo and Jinja for `dimos nav-bench`, which also needs
  `dimos-simulation` and, for the default blueprint, `dimos-unitree`.
- The native modules `MLSPlannerNative`, `LocalPlannerNative` and `TrajectoryFollowerNative`,
  and the Python extension behind `dimos.navigation.global_planner.mls_planner`, are Rust
  programs. A wheel holds none of them.

See the [documentation](https://docs.dimensional.org/) to get started.
