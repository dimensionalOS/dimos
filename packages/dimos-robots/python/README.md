# dimos-robots

More robots for [DimOS](https://github.com/dimensionalOS/dimos), the agentic operating system
for generalist robotics: the Galaxea R1 Pro, the Alfred mobile base, the FlowBase, and a lidar
and camera assembly that maps without a robot. The Unitree robots, the Deep Robotics M20, the
arms and the drone have packages of their own.

The `dimos-*` packages share the `dimos` import namespace and one version number. This one
needs `dimos-core`, `dimos-contracts`, `dimos-arms`, `dimos-control`, `dimos-hardware`,
`dimos-mapping` and `dimos-navigation`.

- `dimos run alfred-nav` drives the Alfred base and `dimos run r1pro-coordinator` the R1 Pro.
- The R1 Pro talks to its hardware over ROS 2, which comes with a ROS installation and not
  with pip. The modules of the package import without it.

See the [documentation](https://docs.dimensional.org/) to get started.
