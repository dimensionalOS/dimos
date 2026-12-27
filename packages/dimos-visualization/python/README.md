# dimos-visualization

The 3D viewer of [DimOS](https://github.com/dimensionalOS/dimos), the agentic operating
system for generalist robotics. The bridge subscribes to the streams of a running robot and
shows its camera, point clouds, maps, paths and model in [Rerun](https://rerun.io). Clicks
and keys in the viewer go back to the robot as goals and velocities.

The `dimos-*` packages share the `dimos` import namespace and one version number. This one
needs `dimos-core` and `dimos-contracts`. Every other package works without it: once it is
installed, a blueprint opens the viewer, and `--viewer none` keeps it closed.

`rerun-bridge` runs the bridge as a program of its own, next to a robot that runs elsewhere.
The model of a robot needs yourdfpy, which does not install on Linux on arm64.

See the [documentation](https://docs.dimensional.org/) to get started.
