# dimos-web

A robot in the browser, for [DimOS](https://github.com/dimensionalOS/dimos), the agentic
operating system for generalist robotics. A blueprint describes its page with `cockpit()`:
video, maps, plots, teleoperation and a chat with the agent. The relay bridge sends the
streams of the robot to a relay over WebTransport, and the relay serves the cockpit and the
web SDK to browsers. `dimos run <blueprint> --local-relay` starts a relay on the robot.

The `dimos-*` packages share the `dimos` import namespace and one version number. This one
needs `dimos-core` and `dimos-contracts`.

- The wheel holds the relay, a [Deno](https://deno.com/) program, with the built cockpit and
  SDK. The first start downloads Deno.
- `dimos-web[webrtc]` adds aiortc and PyAV, for video as WebRTC tracks.

See the [documentation](https://docs.dimensional.org/) to get started.
