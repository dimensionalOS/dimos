# dimos-unitree

The Unitree Go2 and G1 for [DimOS](https://github.com/dimensionalOS/dimos), the agentic
operating system for generalist robotics. The Go2 is driven over WebRTC or DDS, the G1 over
DDS. Both also run in MuJoCo, and the Go2 replays a recording without a robot.

The `dimos-*` packages share the `dimos` import namespace and one version number. This one
needs `dimos-core`, `dimos-contracts`, `dimos-control`, `dimos-hardware`, `dimos-mapping`,
`dimos-navigation` with its extra `pgo`, `dimos-perception` and `dimos-simulation`.

- `dimos run unitree-go2-basic` connects to a Go2. `dimos run unitree-go2` adds mapping,
  loop closure and navigation. With `--replay` both play a recording, with `--simulation`
  they start MuJoCo.
- `dimos-unitree[dds]` adds the SDK of Unitree and CycloneDDS, which `unitree-g1` needs on the
  robot. cyclonedds has no wheel for every Python, and then it builds against the CycloneDDS
  C library.
- `dimos-unitree[onnx]` adds ONNX Runtime for the whole-body policy of the G1 and the
  learned gait of the simulated Go2. Install `onnxruntime-gpu` in its place for an NVIDIA
  GPU.
- The G1 in MuJoCo, `dimos --simulation run unitree-g1`, also needs `dimos-manipulation`,
  which has the coordinator of its arm teleoperation:
  `pip install 'dimos-unitree[onnx]' dimos-manipulation`.
- A heavier blueprint needs more packages, such as `dimos-agents` for
  `unitree-go2-agentic`. The error names the one that is missing.
- The SDK for WebRTC requires `pyaudio`, which pip compiles on Linux. It needs the PortAudio
  headers: `sudo apt-get install portaudio19-dev`.
- The SDK also asks for `opencv-python`, which installs the same `cv2` folder as the
  `opencv-contrib-python` of `dimos-core`. When pip adds `dimos-unitree` to an environment
  that has dimos already, the plain build lands on top, and the contrib modules are gone,
  such as the CSRT tracker of the drone. Put them back with
  `pip install --force-reinstall --no-deps 'opencv-contrib-python>=4.8,<5'`.

See the [documentation](https://docs.dimensional.org/) to get started.
