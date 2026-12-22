# dimos-robots

More robots for [DimOS](https://github.com/dimensionalOS/dimos), the agentic operating system
for generalist robotics: the Deep Robotics Lynx M20, the Galaxea R1 Pro, the Alfred mobile
base, the FlowBase, and a lidar and camera assembly that maps without a robot. The Unitree
robots, the arms and the drone have packages of their own.

The `dimos-*` packages share the `dimos` import namespace and one version number. This one
needs `dimos-core`, `dimos-contracts`, `dimos-arms`, `dimos-control`, `dimos-hardware`,
`dimos-mapping`, `dimos-navigation`, `dimos-orchestration` and `dimos-simulation`.

- `dimos run m20` drives the M20, `dimos run alfred-nav` the Alfred base and
  `dimos run r1pro-coordinator` the R1 Pro.
- `dimos-robots[onnx]` adds ONNX Runtime for the walking policy of the simulated M20. Install
  `onnxruntime-gpu` in its place for an NVIDIA GPU.
- The R1 Pro talks to its hardware over ROS 2, which comes with a ROS installation and not
  with pip. The modules of the package import without it.
- The controller of the M20 is a Rust program. A wheel holds its Python wrapper, and the
  program is built from a checkout of the repository.

See the [documentation](https://docs.dimensional.org/) to get started.
