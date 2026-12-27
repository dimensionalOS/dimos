# dimos-hardware

The sensor drivers of [DimOS](https://github.com/dimensionalOS/dimos), the agentic operating
system for generalist robotics: webcams, RealSense, OAK, Orbbec and ZED cameras, Livox and
RoboSense lidars with Point-LIO odometry, an IMU, and Joy-Cons as a controller. Each driver is
a module that publishes typed streams.

The `dimos-*` packages share the `dimos` import namespace and one version number. This one
needs `dimos-core` and `dimos-contracts`. The drivers of robots and arms are in other
packages.

Some drivers need more than `pip install dimos-hardware`:

- `dimos-hardware[oak]` adds the SDK of the OAK cameras. The SDKs of Orbbec and ZED, and
  GStreamer, do not come from PyPI.
- The lidar drivers and several camera drivers are Rust programs. A wheel holds none of them.
  On its first start such a driver clones the DimOS repository and builds its program there
  with [Nix](https://nixos.org/download). The DimOS AppImage has them all built.

See the [documentation](https://docs.dimensional.org/) to get started.
