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
Use closed, checkpointed recordings. The reader opens an immutable snapshot so it
does not create SQLite sidecar files beside a recording. The caller sends each
worker the same scans. A recording without usable later destinations is skipped.

Allow 4 GB of RAM and about 300 MiB of temporary disk space on comparable inputs,
in addition to the uv cache, recordings and final reports. Two source snapshots
use about 67 MiB together. The command prepares timestamps, goals and evidence
for all recordings first, then keeps compressed maps and routes for one recording
at a time. Larger maps and more recordings need more space.

This checks only the map, costmap and global planner configured by `unitree-go2`.
Every fifth scan we try recorded destinations one to sixteen seconds ahead. The
headline counts paths after the change with lidar evidence. We measure every
available path up to its end, even if it misses the goal. A new near miss can
also be a newly reachable destination. Review lost trips separately.

Expand a card to see other trips within 50 cm of its object or destination.
One extra plan per trip shifts the earlier map 1 cm up to show how a small change
can affect the route. These results cannot predict what the controller would do.

The local HTML contains private camera frames. Use `--no-open --out /path/to/report.html`
to save it and the adjacent JSON without launching a browser.
