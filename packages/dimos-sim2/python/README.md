# dimos-sim2

sim2, the simulator of [DimOS](https://github.com/dimensionalOS/dimos), the agentic operating
system for generalist robotics. A world is composed as USD and runs on MuJoCo or on DimSim.
Simulated bodies, cameras, IMUs and lidars (Livox, Unitree L1) read that world, and the
simulated M20 and the Unitree twins run on it.

The `dimos-*` packages share the `dimos` import namespace and one version number. This one
needs `dimos-core`, `dimos-contracts`, `dimos-hardware`, `dimos-mapping` and
`dimos-simulation`.

- The world messages are defined in `msgs/` of a checkout and made at import time. A wheel
  holds no definitions, so sim2 runs from a checkout of the repository.
- The native sensors (camera, IMU, lidars) are Rust programs built with Nix from a checkout.

See the [documentation](https://docs.dimensional.org/) to get started.
