# dimos-control

The control loop of [DimOS](https://github.com/dimensionalOS/dimos), the agentic operating
system for generalist robotics. One coordinator ticks at a fixed rate, reads the state of the
joints and the base, lets its tasks compute commands (trajectories, velocities, path
following, learned policies) and sends the result to the hardware. The package also holds the
interface an arm driver implements, and the calibration of an arm.

The `dimos-*` packages share the `dimos` import namespace and one version number. This one
needs `dimos-core` and `dimos-contracts`. The drivers of real arms and the inverse kinematics
are in other packages.

A learned policy needs ONNX Runtime: install `dimos-control[onnx]`, or `onnxruntime-gpu` in
its place for an NVIDIA GPU.

See the [documentation](https://docs.dimensional.org/) to get started.
