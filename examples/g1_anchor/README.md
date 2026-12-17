# Anchor 1 on the G1 in Sim2

The `g1_anchor` task runs Archon's released ONNX encoder, decoder and MotionBricks planner through `G1MotorCoordinator`. The example is a stepped local simulation of a Model 15 G1. It only opens local pipes to two CPU programs. It has no hardware transport, live clock, upper-body teleoperation or packing action.

## Build on Apple Silicon

Use a separate virtual environment. Install Xcode command line tools, Homebrew Eigen, Git and uv. Review the [upstream terms](https://github.com/ArchonRobotics/anchor/blob/6a0bb0baa58d48ae598df4993d323c11f5a8c5a1/NOTICE) before downloading. Archon's [weights and deployment metadata](https://github.com/ArchonRobotics/anchor/blob/6a0bb0baa58d48ae598df4993d323c11f5a8c5a1/policy/anchor_1_release_v0/LICENSE) carry CC BY-NC 4.0. NVIDIA's MotionBricks weights carry separate terms. The installer downloads these into your local runtime directory. None are packaged with DimOS.

Run these commands from the DimOS checkout.

```sh
uv sync --locked --no-editable --python 3.12 --extra control --extra unitree --extra unitree-dds --extra sim --extra cpu --extra real2sim
runtime="$HOME/.cache/dimos/anchor1"
examples/g1_anchor/build-macos "$runtime"
.venv/bin/python -I examples/g1_anchor/demo_sim.py --runtime "$runtime"
.venv/bin/python -I examples/g1_anchor/demo_sim.py --runtime "$runtime" --interactive
```

The build pins the Archon source commit, both weight archives, ONNX Runtime for arm64 and the JSON header. It uses the system C++ compiler, zlib and Homebrew Eigen. The patch excludes the TensorRT path for the CPU build and fixes a read past the XML terminator in the upstream FK parser. All edits happen in an extracted source tree under the runtime directory.

The example arms and activates the simulated coordinator, then stands for two seconds. Headless mode sends a four-second velocity command and releases for three seconds. Use `--velocity 0 0 0.4` to try an in-place turn. Interactive mode binds W/S to forward/back, A/D to strafe and Q/E to turn. Release keys to request zero velocity. Escape or closing the window exercises the shared stop and exits.

## Integration boundary

* The coordinator receives measured encoders and pelvis IMU at 50 Hz of simulation time. It arbitrates commands, dispatches `twist_command` and owns the shared stop. The task publishes all 29 joint positions in G1 order with the released policy's gains. It uses Archon's local relocation mode without simulator root translation.
* The planner starts on the first motion request. Its wrapper maps body velocity and yaw rate to movement and facing, uses the upstream PlannerTurnInput filter and 10 Hz planner schedule, blends plans, applies foot separation, and uses the upstream forward kinematics to produce five frames of pelvis, wrist and ankle targets. During release and input expiry, planning continues with zero velocity so that the last step can land.
* The evaluator advances the plant only after a full command. It uses a process-local simulation clock, as in the other stepped G1 evaluations. Initialization and planner updates can take longer than a 20 ms period. This example makes no real-time scheduling claim.
* The registered task can be tested without downloading model weights with `python -m pytest dimos/control/tasks/g1_anchor_task`. The native demo additionally needs the files above. Run each demo in its own process.
