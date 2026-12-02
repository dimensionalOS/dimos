# R1 Pro teleoperation in sim2

Branch: `pim/feat/r1pro-joylo-sim2`, stacked on `pim/feat/r1pro-teleop`.
Use the hardware branch for physical R1 teleop. This extension supplies the
simulated robot behind the same input, control and recording contracts.

```text
pim/feat/r1pro-teleop       Shared teleop, hardware, recording, model serving
            |
            +-- pim/feat/r1pro-joylo-sim2
                sim2 runtime, R1 simulation, scenes and camera renderers
```

## Scope

- `dimos/sim2`: physics, simulated sensors, camera workers and scene tools.
- `dimos/robot/galaxea/r1pro/sim`: R1 model, servo, mobile base and connection.
- `r1pro_joylo.py`: `r1pro-openarm-joylo-sim2`, built from shared teleop inputs.
- Office pickables and tote scenes, MuJoCo cameras and the optional Unreal renderer.
- Simulation dependency declarations, sensor message support and simulation CI.

The extension preserves the existing simulation implementation; splitting it
has not retuned dynamics or changed camera performance. Shared USD model/asset
serving stays in the base branch because real-hardware visualization uses it.
The original commits, including collaborator merges, remain in both histories.
The review boundary is the diff from `pim/feat/r1pro-teleop` to this branch.

## Run

Use Python 3.12 for the MuJoCo 4 USD importer and the branch's frozen lockfile.
The simulator needs the normal `sim`, `web`, `planning`, `leader-teleop` and
`joycon-teleop` extras, plus test/development dependencies when running checks.
The SF555 office assets are private and must already be available in the DimOS
cache; see [scene preparation](/docs/development/sim2-sf555.md).

```bash skip
dimos run r1pro-openarm-joylo-sim2 \
  --recorder.recording <new-local-recording-folder> \
  --episodes.task "pick up the tote"
```

The simulator starts with optional leader ports. Without attached leaders,
JoyLo stays paused and headset/browser control remains available. With leaders,
provide `--r1proleaderconnection.left-serial-port` and
`--r1proleaderconnection.right-serial-port` as on hardware. Simulation uses
unfiltered leader readings, 1.5 rad/s arm limits and 0.5 rad/s torso limits.
Hardware defaults are owned by the base branch and can differ.

To use a prepared tote or other scene containing the R1 robot, add
`--usdmanager.model <scene.usda>`. For an MJCF environment without a robot:

```bash skip
python -m dimos.sim2.scenes.mjcf <environment-directory> \
  --output <converted-scene-directory> --near 0 0
python -m dimos.sim2.scenes.compose --blueprint r1pro-openarm-joylo-sim2 \
  --environment <converted-scene-directory>/scene.usda --place 0 0 0 \
  --output <r1-scene.usda>
```

Recording uses the shared Rust recorder and episode controls. Simulation wrist
images are 1280x720; the hardware collection profile declares 640x480. The
same action/observation layout and quality validation apply, with resolutions
recorded explicitly in the schema. Hardware's external operator camera is an
auxiliary stream, not a simulated sensor.

## Validation and limitations

Simulation-specific collection and leader-input checks live beside the R1 sim
adapter. Hardware tests do not import the simulator. The split is checked with
blueprint/recording parity, servo and connection tests and scene composition.
It does not establish physical grasp fidelity or sustained camera throughput.
This remains the existing unmerged simulation stack, not a fresh port onto
current main. See [shared backend RPCs](/docs/development/r1pro-teleop-backend.md)
and [sim2 architecture](/docs/development/sim2/README.md).
