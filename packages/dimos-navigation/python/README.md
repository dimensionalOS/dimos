# dimos-navigation

Navigation for [DimOS](https://github.com/dimensionalOS/dimos), the agentic operating system
for generalist robotics. It plans a path across a cost map or a 3D voxel map, follows it,
replans around new obstacles, explores unknown space and patrols a known one. `dimos
nav-bench` measures a navigation stack in simulated worlds or on recorded Go2 lidar.

The `dimos-*` packages share the `dimos` import namespace and one version number. This one
needs `dimos-core`, `dimos-contracts`, `dimos-mapping` and `dimos-astar`, the compiled A*
search.

- `dimos-navigation[pgo]` adds GTSAM for the loop closure of `PGOVoxelMapper`. It has no
  wheel for Python 3.10 on Linux.
- `dimos-navigation[bench]` adds MuJoCo and Jinja for the simulation benchmark, which also needs
  `dimos-simulation` and, for the default blueprint, `dimos-unitree`.
- The native modules `MLSPlannerNative`, `LocalPlannerNative` and `TrajectoryFollowerNative`,
  and the Python extension behind `dimos.navigation.global_planner.mls_planner`, are Rust
  programs. A wheel holds none of them.

See the [documentation](https://docs.dimensional.org/) to get started.

## Check a mapping or planning change on real lidar

In a trusted checkout with the Go2 dependencies installed, run
`dimos nav-bench recordings /path/to/recordings`. Pass a directory or individual local
`.db` files with world-frame lidar and odometry. The baseline is `main` and the new side is
your working tree, including uncommitted changes. Use `--baseline REF` and `--new REF`
to select two local commits. Each side uses the current Python environment and its own
sources. The native A* build uses the offline uv cache populated by `uv sync --frozen`.
Commits are unpacked into temporary directories without registering Git worktrees.
The caller streams the same scans from the read-only recording to each worker.

Allow 4 GB of RAM and about 300 MiB of temporary disk space for a serial comparison
on similar inputs, in addition to the uv cache, recordings and final reports.
The longest Go2 office recording used about 62 MiB for compressed maps, routes,
poses and evidence for both versions together. Two source snapshots took about
67 MiB more before build files and filesystem overhead. The command releases each
recording's files before starting the next one. Larger maps need more space.
`--parallel` can run two recordings and up to four workers at once.

The report compares planned routes to recorded destinations against body-height lidar
returns from before and after each plan. It runs the mapper and global planner offline.
It cannot predict how the controller or a later replan would react. Review new near
misses and lost destinations even when the total improves. Each card groups trips
from one recording within 50 cm of the worst example's object or destination.
Expand the trip count to see the times. Three extra plans per trip shift the earlier
map by 1 cm right, up and left while keeping the robot and evidence fixed. These
counts show how easily a route can change. They are not a pass or fail rule.

The local HTML contains private camera frames. Use `--no-open --out /path/to/report.html`
to save it and the adjacent JSON without launching a browser.
