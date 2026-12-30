# dimos-simulation

The simulators of [DimOS](https://github.com/dimensionalOS/dimos), the agentic operating
system for generalist robotics. A MuJoCo world that a robot walks or drives in, simulated
lidars (Livox Mid-360, RoboSense Airy) and depth cameras, procedural scenes built from a
seed, a simulated arm that takes the commands of a real one, and the connections to Habitat
and DimSim.

The `dimos-*` packages share the `dimos` import namespace and one version number. This one
needs `dimos-core[usd]`, `dimos-contracts`, `dimos-control`, `dimos-hardware` and `dimos-mapping`.
The simulated Go2, G1 and M20 are in the packages of those robots.

- `dimos-simulation[onnx]` adds ONNX Runtime, which the learned gaits of the Go2 run on.
  Install `onnxruntime-gpu` in its place for an NVIDIA GPU.
- `dimos-simulation[sim2]` adds MuJoCo's native USD reader on Python 3.11–3.13
  (macOS and Linux x86_64). In a checkout, run
  `uv sync --package dimos-simulation --extra sim2 --python 3.12`.
  The `SimModule` in `dimos.sim2.modules.sim` runs the physics backend and publishes a
  timestamped world state. The DimSim backend uses Deno and Rapier.
- The wheel includes small USD scenes and a toy robot. Other models download on first use.
- `HabitatConnection` runs Habitat in a Python of its own, which is built once with Nix. A
  wheel holds no simulator.
- DimSim, the simulator in the browser, runs only from a checkout of the repository.

See the [documentation](https://docs.dimensional.org/) to get started.
