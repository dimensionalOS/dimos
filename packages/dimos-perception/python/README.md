# dimos-perception

What a [DimOS](https://github.com/dimensionalOS/dimos) robot sees. DimOS is the agentic
operating system for generalist robotics. This package finds AprilTag and ArUco markers and
their pose, tracks objects in images and point clouds, places what a camera sees in 3D,
remembers where the robot saw what, and calibrates cameras (`dimos cameracalibrate`).

The `dimos-*` packages share the `dimos` import namespace and one version number. This one
needs `dimos-core` and `dimos-contracts`. The detectors and models that run on PyTorch are
in `dimos-models`. A module that needs one names that package when it is missing.

- `dimos-perception[apriltag]` adds what `dimos apriltag` needs to make printable tags.
- `dimos-perception[spatial-memory]` adds the vector store and the CLIP model of the spatial
  memory. They run on ONNX Runtime, without PyTorch.
- The native modules `Depth2DepthCloud` and `FiducialDetector` are Rust programs. A wheel
  holds none of them.

See the [documentation](https://docs.dimensional.org/) to get started.
