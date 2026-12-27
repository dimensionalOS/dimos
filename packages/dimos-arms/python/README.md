# dimos-arms

Robot arms for [DimOS](https://github.com/dimensionalOS/dimos), the agentic operating system
for generalist robotics: the UFactory xArm 6 and 7, the AgileX Piper, the OpenYAM and the
dual OpenYAM, the OpenArm, the Fairino FR5, the Galaxea A1Z, the A-750, and the Damiao arms
of Seeed and MakerMods. Each arm has a connection that turns joint commands into the calls
of its SDK, and blueprints that put it under the control loop and a motion planner.

The `dimos-*` packages share the `dimos` import namespace and one version number. This one
needs `dimos-core` with its extra `xacro`, `dimos-contracts`, `dimos-control` and
`dimos-manipulation`.

- `dimos run coordinator-mock` runs the control loop on an arm without hardware. A
  `coordinator-*` or `*-planner-coordinator` blueprint drives a real arm.
- `dimos-arms[feetech]` adds the SDK of the Feetech servos, for a leader arm that an
  operator moves by hand.
- The SDKs of the A1Z and the A-750 are not on PyPI. The error of each connection says how
  to install its SDK.
- A heavier blueprint needs more packages, such as `dimos-teleop` for a keyboard,
  `dimos-imitation` to record demonstrations or `dimos-agents` for an agent. The error names
  the one that is missing.

See the [documentation](https://docs.dimensional.org/) to get started.
