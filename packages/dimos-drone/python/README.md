# dimos-drone

DJI drones for [DimOS](https://github.com/dimensionalOS/dimos), the agentic operating system
for generalist robotics. The drone is reached over MAVLink through the RosettaDrone bridge:
telemetry and odometry come in, velocity and position commands go out, and the video of the
camera is read with GStreamer.

The `dimos-*` packages share the `dimos` import namespace and one version number. This one
needs `dimos-core`, `dimos-contracts` and `dimos-web`.

- `dimos run drone-basic` starts the connection, the camera and the web dashboard.
- `dimos run drone-agentic` adds an agent with flight, map and tracking skills. It needs
  `dimos-agents`, `dimos-mapping` and `dimos-models`, and the error names the one that is
  missing.
- The video needs GStreamer on the machine (`gst-launch-1.0` with the H.264 plug-ins).

See the [documentation](https://docs.dimensional.org/) to get started.
