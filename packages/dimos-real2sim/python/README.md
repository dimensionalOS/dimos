# dimos-real2sim

Calibrate a video with measured lengths, markers or LiDAR. Build editable USD
geometry and check the export against photographs and contact probes.
Use Python 3.12 on Apple Silicon (macOS 14 or newer) or x86-64 Linux for
the complete native workflow.

```sh
python -m pip install dimos-real2sim
dimos real2sim --help
dimos real2sim guide
dimos real2sim guide --video
dimos real2sim tools
```

The Python API lives in `dimos.real2sim.survey` and `dimos.real2sim.scenes`.
The wheel includes the CLI, guides, inspectors and USD schema. The tools work
offline. A human or an agent writes the scene program using the measured
evidence. Only `dimos real2sim run` requires the optional dimOS agent harness
and a configured model in a source checkout.

A finished USDZ contains the editable scene and its local assets. A consumer
can load it with a compatible USD reader without installing dimos-real2sim.
