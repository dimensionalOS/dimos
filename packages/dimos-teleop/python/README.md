# dimos-teleop

Teleoperation for [DimOS](https://github.com/dimensionalOS/dimos), the agentic operating
system for generalist robotics. A person drives a robot or an arm from a Meta Quest or PICO
headset (WebXR), from a phone, from the keyboard, or from a browser anywhere through the
hosted service. The package holds the modules that take those inputs, the pages the
headset and the phone open, and the modules of the hosted link: camera mux, minimap, command
and statistics.

The `dimos-*` packages share the `dimos` import namespace and one version number. This one
needs `dimos-core`, `dimos-contracts` and `dimos-control`. The blueprints that join it to a
robot are in the package of that robot.

- The headset and the phone need HTTPS. The module makes a certificate on its first start,
  with `openssl`, in `~/.local/state/dimos/assets/teleop_certs`.
- The hosted link sends video over WebRTC, which is `dimos-core[webrtc]`.

See the [documentation](https://docs.dimensional.org/) to get started.
