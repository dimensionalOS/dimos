<div align="center">

<img width="1000" alt="banner_bordered_trimmed" src="https://github.com/user-attachments/assets/64f13b39-da06-4f58-add0-cfc44f04db4e" />

<h2>The Agentive Operating System for Physical Space</h2>

[![Discord](https://img.shields.io/discord/1341146487186391173?style=flat-square&logo=discord&logoColor=white&label=Discord&color=5865F2)](https://discord.gg/dimos)
[![Stars](https://img.shields.io/github/stars/dimensionalOS/dimos?style=flat-square)](https://github.com/dimensionalOS/dimos)
[![Forks](https://img.shields.io/github/forks/dimensionalOS/dimos?style=flat-square)](https://github.com/dimensionalOS/dimos/fork)
[![Contributors](https://img.shields.io/github/contributors/dimensionalOS/dimos?style=flat-square)](https://github.com/dimensionalOS/dimos/graphs/contributors)
[![Docs](https://img.shields.io/badge/Docs-docs.dimensional.org-1682a3?style=flat-square&logo=readthedocs&logoColor=white)](https://docs.dimensional.org)
![Nix](https://img.shields.io/badge/Nix-flakes-5277C3?style=flat-square&logo=NixOS&logoColor=white)
![NixOS](https://img.shields.io/badge/NixOS-supported-5277C3?style=flat-square&logo=NixOS&logoColor=white)
![CUDA](https://img.shields.io/badge/CUDA-supported-76B900?style=flat-square&logo=nvidia&logoColor=white)
[![Docker](https://img.shields.io/badge/Docker-ready-2496ED?style=flat-square&logo=docker&logoColor=white)](https://www.docker.com/)

<a href="https://trendshift.io/repositories/23169" target="_blank"><img src="https://trendshift.io/api/badge/repositories/23169" alt="dimensionalOS%2Fdimos | Trendshift" style="width: 250px; height: 55px;" width="250" height="55"/></a>

<big><big>

[Docs](https://docs.dimensional.org) •
[Research](https://research.dimensional.org/) •
[Demos](https://demos.dimensional.org/archive) •
[Hardware](#hardware) •
[Installation](#installation) •
[Agent CLI & MCP](#agent-cli-and-mcp) •
[Blueprints](#blueprints) •
[dimTELE: Remote Teleop](#dimtele-remote-teleop) •
[Development](#development)

</big></big>

</div>

# About

Dimensional is the open-source operating system for general robotics. We are a runtime, SDK, and operating system that natively supports robotics primitives like navigation, manipulation, perception, spatial memory, and agentic control across all types of hardware (humanoids, drones, manipulators, quadrupeds). With Dimensional, your agent can control robots by tool calling our primitives for classical use cases in real time while using a model (VLA, LLM, frontier robotics models, etc) for learned policies. Dimensional also offers teleoperation and data management tools as hosted services or locally to help developers collect data and train policies.

<table>
  <tr>
    <td align="center" width="50%">
      <a href="packages/dimos-navigation/docs/capabilities/navigation/index.md"><img src="assets/readme/navigation.gif" alt="Navigation" width="100%"></a>
    </td>
    <td align="center" width="50%">
      <a href="packages/dimos-arms/docs/capabilities/manipulation/agentic.md"><img src="assets/readme/agentic_manipulation.gif" alt="Agentive Manipulation" width="100%"></a>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <h3><a href="packages/dimos-navigation/docs/capabilities/navigation/index.md">Navigation and Mapping</a></h3>
      <a href="https://x.com/stash_pomichter/status/2010471593806545367">Watch video</a>
    </td>
    <td align="center" width="50%">
      <h3><a href="packages/dimos-arms/docs/capabilities/manipulation/agentic.md">Agentive Manipulation</a></h3>
      <a href="https://x.com/stash_pomichter/status/2036244936027414711">Watch video</a>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <a href="packages/dimos-agents/docs/capabilities/agents/index.md"><img src="assets/readme/agentic_control.gif" alt="Agents" width="100%"></a>
    </td>
    <td align="center" width="50%">
      <a href="packages/dimos-core/docs/capabilities/memory/index.md"><img src="assets/readme/spatial_memory.gif" alt="Spatial Memory" width="100%"></a>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <h3><a href="packages/dimos-agents/docs/capabilities/agents/index.md">Agentive Control, MCP</a></h3>
      <a href="https://x.com/stash_pomichter/status/2015912688854200322">Watch video</a>
    </td>
    <td align="center" width="50%">
      <h3><a href="packages/dimos-core/docs/capabilities/memory/index.md">Spatial Memory</a></h3>
      <a href="https://x.com/stash_pomichter/status/1980741077205414328">Watch video</a>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <a href="https://x.com/stash_pomichter/status/2064831743195295759"><img src="assets/readme/drone_swarm.gif" alt="Drone Swarm" width="100%"></a>
    </td>
    <td align="center" width="50%">
      <img src="assets/readme/perception.png" alt="Perception" width="100%">
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <h3>Agentive Control, Drone Swarm</h3>
      <a href="https://x.com/stash_pomichter/status/2064831743195295759">Watch video</a>
    </td>
    <td align="center" width="50%">
      <h3>Perception</h3>
    </td>
  </tr>
</table>


# Hardware

<table>
  <tr>
    <td><b>Quadrupeds</b></td>
    <td>
      <a href="packages/dimos-unitree/docs/platforms/quadruped/go2/index.md"><img src="assets/readme/tier-stable.svg" width="14" height="14" alt="stable">&nbsp;Unitree&nbsp;Go2&nbsp;pro/&#8288;air</a>&nbsp;·
      <a href="packages/dimos-robots/python/dimos/robot/deeprobotics/m20/deploy/README.md"><img src="assets/readme/tier-alpha.svg" width="14" height="14" alt="alpha">&nbsp;Deep&nbsp;Robotics&nbsp;Lynx&nbsp;M20</a>&nbsp;·
      <a href="packages/app/docs/platforms/quadruped/spot/index.md"><img src="assets/readme/tier-experimental.svg" width="14" height="14" alt="experimental">&nbsp;Boston&nbsp;Dynamics&nbsp;Spot</a>
    </td>
  </tr>
  <tr>
    <td><b>Humanoids</b></td>
    <td>
      <a href="packages/dimos-unitree/docs/platforms/humanoid/g1/index.md"><img src="assets/readme/tier-beta.svg" width="14" height="14" alt="beta">&nbsp;Unitree&nbsp;G1</a>&nbsp;·
      <a href="packages/dimos-robots/python/dimos/robot/galaxea/r1pro/README.md"><img src="assets/readme/tier-alpha.svg" width="14" height="14" alt="alpha">&nbsp;Galaxea&nbsp;R1&nbsp;Pro</a>
    </td>
  </tr>
  <tr>
    <td><b>Arms</b></td>
    <td>
      <a href="packages/dimos-manipulation/docs/capabilities/manipulation/index.md"><img src="assets/readme/tier-stable.svg" width="14" height="14" alt="stable">&nbsp;UFactory&nbsp;xArm&nbsp;6/&#8288;7,&nbsp;Lite6</a>&nbsp;·
      <a href="packages/dimos-arms/docs/capabilities/manipulation/piper_integration.md"><img src="assets/readme/tier-stable.svg" width="14" height="14" alt="stable">&nbsp;AgileX&nbsp;Piper</a>&nbsp;·
      <a href="packages/dimos-arms/docs/capabilities/manipulation/openyam_integration.md"><img src="assets/readme/tier-beta.svg" width="14" height="14" alt="beta">&nbsp;OpenYAM</a>&nbsp;·
      <a href="packages/dimos-arms/docs/capabilities/manipulation/openarm_integration.md"><img src="assets/readme/tier-beta.svg" width="14" height="14" alt="beta">&nbsp;OpenArm</a><br>
      <a href="packages/dimos-arms/docs/capabilities/manipulation/a1z.md"><img src="assets/readme/tier-alpha.svg" width="14" height="14" alt="alpha">&nbsp;Galaxea&nbsp;A1Z</a>&nbsp;·
      <a href="packages/dimos-arms/docs/capabilities/manipulation/makermods_metal_integration.md"><img src="assets/readme/tier-alpha.svg" width="14" height="14" alt="alpha">&nbsp;MakerMods&nbsp;Metal</a>&nbsp;·
      <a href="packages/dimos-arms/docs/capabilities/manipulation/seeed_b601_dm_integration.md"><img src="assets/readme/tier-alpha.svg" width="14" height="14" alt="alpha">&nbsp;Seeed&nbsp;reBot&nbsp;B601-&#8288;DM</a>&nbsp;·
      <a href="packages/dimos-arms/docs/capabilities/manipulation/a750.md"><img src="assets/readme/tier-experimental.svg" width="14" height="14" alt="experimental">&nbsp;A-&#8288;750</a>
    </td>
  </tr>
  <tr>
    <td><b>Drones</b></td>
    <td>
      <a href="packages/dimos-drone/python/dimos/robot/drone/README.md"><img src="assets/readme/tier-alpha.svg" width="14" height="14" alt="alpha">&nbsp;DJI&nbsp;(via&nbsp;RosettaDrone&nbsp;/&nbsp;MAVLink)</a>
    </td>
  </tr>
  <tr>
    <td><b>Sensors&nbsp;&amp;&nbsp;teleop</b></td>
    <td>
      <a href="packages/dimos-navigation/docs/capabilities/navigation/ray_tracing.md"><img src="assets/readme/tier-beta.svg" width="14" height="14" alt="beta">&nbsp;Livox&nbsp;Mid-&#8288;360</a>&nbsp;·
      <a href="packages/dimos-hardware/python/dimos/hardware/sensors/camera/realsense/README.md"><img src="assets/readme/tier-beta.svg" width="14" height="14" alt="beta">&nbsp;Intel&nbsp;RealSense</a>&nbsp;·
      <a href="packages/dimos-teleop/python/dimos/teleop/README.md"><img src="assets/readme/tier-beta.svg" width="14" height="14" alt="beta">&nbsp;Meta&nbsp;Quest&nbsp;/&nbsp;PICO</a>&nbsp;·
      <a href="https://github.com/dimensionalOS/openFT-sensor"><img src="assets/readme/tier-experimental.svg" width="14" height="14" alt="experimental">&nbsp;Force&nbsp;Torque&nbsp;Sensor</a>
    </td>
  </tr>
</table>
<br>
<div align="right">
<img src="assets/readme/tier-stable.svg" width="14" height="14" alt="stable"> stable <img src="assets/readme/tier-beta.svg" width="14" height="14" alt="beta"> beta <img src="assets/readme/tier-alpha.svg" width="14" height="14" alt="alpha"> alpha <img src="assets/readme/tier-experimental.svg" width="14" height="14" alt="experimental"> experimental

</div>

# Try DimOS

Paste this into Claude Code, Cursor or Codex. It installs DimOS and plays back a recorded robot session.

```text
Install DimOS from https://github.com/dimensionalOS/dimos and run the Go2 replay demo.
```

# Installation

## Guided installation (recommended)

Use the official installer to set up system dependencies, Python, and dimOS:

```sh skip
curl -fsSL https://raw.githubusercontent.com/dimensionalOS/dimos/main/scripts/install.sh | bash
```

> See [`scripts/install.sh --help`](scripts/install.sh) for non-interactive and advanced options.

`dimos` on PyPI is 0.0.16.post1, the last release that was one package, and it gets no newer one. The whole system is now a checkout or the AppImage. The libraries are the `dimos-*` packages. [What to install](docs/installation/packages.md) says which one you need.

See [installer options](docs/installation/index.md), or platform notes:

- <img src="assets/readme/tier-stable.svg" width="14" height="14" alt="stable"> [Ubuntu 22.04 / 24.04 / 26.04](docs/installation/ubuntu.md)
- [NixOS / General Linux (not CI-tested)](docs/installation/nix.md)
- <img src="assets/readme/tier-alpha.svg" width="14" height="14" alt="alpha"> [macOS](docs/installation/osx.md)

> Full system requirements, tested configs, and dependency tiers: [docs/requirements.md](docs/requirements.md)

On an Apple Silicon Mac, [save your first Go2 camera frame](docs/installation/osx.md#read-a-go2-camera-frame) from a recording without a robot or webcam.

## Manual installation

If you need to install without the script, follow the system-package and Python steps for [Ubuntu](docs/installation/ubuntu.md#manual-installation), [macOS](docs/installation/osx.md#manual-installation), or [Nix](docs/installation/nix.md#manual-installation).

## Quickstart

For the replay walkthrough and a first Python edit, follow the [laptop quickstart](docs/quickstart.md#run-your-first-replay).

Activate the environment using the command printed by the installer, then run:

```bash
# Replay a recorded quadruped session (no hardware needed)
# NOTE: First run will show a black rerun window while ~75 MB of data downloads
dimos --replay run unitree-go2
```

```bash
# Run Go2 mapping and navigation in MuJoCo without ROS
dimos --simulation run unitree-go2
```

For G1 simulation, run `dimos list`. If you see `unitree-g1-sim` (dimOS 0.0.16.post1), use `dimos --simulation run unitree-g1-sim`. On `main`, use `dimos --simulation run unitree-g1`.
See [Viewer Backends](packages/dimos-visualization/docs/usage/visualization.md) to open Rerun in a browser or turn it off.

```bash
# Control a real robot (Unitree quadruped over WebRTC)
export ROBOT_IP=<YOUR_ROBOT_IP>
dimos run unitree-go2
```

# Featured Runfiles

| Run command | What it does |
|-------------|-------------|
| `dimos --replay run unitree-go2` | Quadruped navigation replay — SLAM, costmap, A* planning |
| `dimos --simulation run unitree-go2-agentic` | Quadruped agentic + MCP server in simulation |
| `dimos --simulation run unitree-g1` | G1 in MuJoCo on `main` ([choose the blueprint for your version](docs/quickstart.md#simulation-mujoco)) |
| `dimos --replay run drone-basic` | Drone video + telemetry replay |
| `dimos --replay run drone-agentic` | Drone + LLM agent with flight skills (replay) |
| `dimos run demo-camera` | Webcam demo — no hardware needed |
| `dimos run keyboard-teleop-xarm7 --choice arm=mock` | Keyboard teleop with mock xArm7 |
| `dimos --simulation run unitree-go2-agentic-ollama` | Quadruped agentic with local LLM (requires [Ollama](https://ollama.com) + `ollama serve`) |

To search recorded frames by text and see where the camera was, follow the [Go2 recording search example](packages/dimos-core/docs/capabilities/memory/index.md).

A checkout runs all of these. dimOS 0.0.16.post1 from PyPI needs its `drone` extra for the drone replays and its `manipulation` extra for the xArm7. There the xArm7 command takes no `--choice`. See [what to install](docs/installation/packages.md).

> Full blueprint docs: [Blueprints](packages/dimos-core/docs/usage/blueprints.md)

# Agent CLI and MCP

The `dimos` CLI manages the full lifecycle — run blueprints, inspect state, interact with agents, and call skills via MCP.

```bash
dimos run unitree-go2-agentic --daemon   # Start in background
dimos status                              # Check what's running
dimos log -f                              # Follow logs
dimos agent-send "explore the room"       # Send agent a command
dimos mcp list-tools                      # List available MCP skills
dimos mcp call move_to --arg x=0.5 --arg relative=true  # Call a skill directly
dimos stop                                # Shut down
```

> Full CLI reference: [CLI Reference](packages/dimos-core/docs/usage/cli.md)
>
> Connect a coding agent (Claude Code, Codex, Cursor, …): [MCP server README](packages/dimos-agents/python/dimos/agents/mcp/README.md)

[Give Claude Code, Codex or Gemini in Antigravity a simulated robot camera](packages/dimos-agents/docs/capabilities/agents/robot-camera.md) and test a Python skill over MCP.

# dimTELE: Remote Teleop

**dimTELE** is hosted teleoperation for DimOS robots: operate them remotely from any browser or Quest headset over WebRTC. The robot dials out to a hosted broker, so you don't need to open any inbound ports on the robot's network. It works behind a home router, on Wi-Fi, wired LAN, or cellular.

1. Open the [Dimensional console](https://console.dimensional.org/console/keys), sign in, and create an API key (**API keys → Create key**).
2. Run a teleop blueprint on the robot, passing the key as `TRANSPORTS__BROKER__API_KEY`:

   ```bash
   # Robot dials out to the broker with your API key
   TRANSPORTS__BROKER__API_KEY=<your-api-key> \
   dimos run teleop-hosted-go2-transport
   ```

3. Your robot appears under **Available Robots** — click **Connect** and drive the robot from the browser.

| Blueprint | Notes |
|-----------|-------|
| `teleop-hosted-go2-transport` | Browser teleop — drive + camera + minimap + click-to-nav (recommended) |
| `teleop-hosted-go2-multicam` | Adds a second RealSense, operator-selectable, mux'd into one video track |

> Full guide: [dimTELE](packages/dimos-teleop/docs/capabilities/teleoperation/hosted.md) • [WebRTC internals](packages/dimos-teleop/python/dimos/teleop/hosted/README.md)

For headset control and demonstration collection:

- [Control a stationary Unitree G1 EDU’s arms with a Quest headset](packages/dimos-unitree/docs/platforms/humanoid/g1/index.md#4-start-g1-teleoperation) using local WebXR, not the hosted broker. This does not control walking.
- [Collect OpenYAM arm demonstrations for imitation learning](packages/dimos-imitation/docs/capabilities/manipulation/imitation-learning.md) with an existing Quest teleoperation setup, then export the episodes as a LeRobot dataset.

# Usage

## Use DimOS as a Library

See below a simple robot connection module that sends streams of continuous `cmd_vel` to the robot and receives `color_image` to a simple `Listener` module. DimOS Modules are subsystems on a robot that communicate with other modules using standardized messages.

```py skip
import threading, time, numpy as np
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat

class RobotConnection(Module):
    cmd_vel: In[Twist]
    color_image: Out[Image]

    @rpc
    def start(self):
        threading.Thread(target=self._image_loop, daemon=True).start()

    def _image_loop(self):
        while True:
            img = Image.from_numpy(
                np.zeros((120, 160, 3), np.uint8),
                format=ImageFormat.RGB,
                frame_id="camera_optical",
            )
            self.color_image.publish(img)
            time.sleep(0.2)

class Listener(Module):
    color_image: In[Image]

    @rpc
    def start(self):
        self.color_image.subscribe(lambda img: print(f"image {img.width}x{img.height}"))

if __name__ == "__main__":
    ModuleCoordinator.build(
        autoconnect(
            RobotConnection.blueprint(),
            Listener.blueprint(),
        )
    ).loop()
```

## Blueprints

Blueprints are instructions for how to construct and wire modules. We compose them with
`autoconnect(...)`, which returns a `MetaBlueprint`. Call `.solidify()` to resolve
choices into a concrete `Blueprint`; streams connect by `(name, type)`.

Blueprints can be composed, remapped, and have transports overridden if `autoconnect()` fails due to conflicting variable names or `In[]` and `Out[]` message types.

A blueprint example that connects the image stream from a robot to an MCP-backed LLM agent for reasoning and action execution.
```py skip
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.transport_factory import make_transport
from dimos.msgs.sensor_msgs.Image import Image
from dimos.robot.unitree.go2.connection import GO2Connection
from dimos.agents.agent import Agent
from dimos.agents.mcp.mcp_server import McpServer
from dimos.agents.skills.observe_skill import ObserveSkill

blueprint = autoconnect(
    GO2Connection.blueprint(),
    ObserveSkill.blueprint(),
    McpServer.blueprint(),
    Agent.blueprint(),
).transports({("color_image", Image): make_transport("go2/color_image", Image)})

# Run the blueprint
if __name__ == "__main__":
    ModuleCoordinator.build(blueprint).loop()
```

For a camera example with a local model, see [Visual questions on a Unitree Go2](packages/dimos-agents/docs/capabilities/agents/vision.md).

[Control a simulated Go2 from your own Python agent](packages/dimos-unitree/docs/platforms/quadruped/go2/python-agent.md). Measure a short walk and ask Ollama to describe the camera view.

## Library API

- [Modules](packages/dimos-core/docs/usage/modules.md)
- [LCM](packages/dimos-core/docs/usage/lcm.md)
- [Blueprints](packages/dimos-core/docs/usage/blueprints.md)
- [Transports](packages/dimos-core/docs/usage/transports/index.md) — Zenoh, LCM, DDS, ROS 2
- [Data Streams](packages/dimos-core/docs/usage/data_streams/index.md)
- [Configuration](packages/dimos-core/docs/usage/configuration.md)
- [Visualization](packages/dimos-visualization/docs/usage/visualization.md)
- [Web](packages/dimos-web/docs/web/index.md): cockpit, web SDK, relay

## Demos

<img src="assets/readme/dimos_demo.gif" alt="DimOS Demo" width="100%">

# Development

## Develop on DimOS

```sh skip
export GIT_LFS_SKIP_SMUDGE=1
git clone https://github.com/dimensionalOS/dimos.git
cd dimos

# Run the default test suite (uv run syncs deps on demand; --all-groups
# only needed for self-hosted tests / mypy — see docs/development/testing.md)
uv run pytest --numprocesses=auto
```


## Multi Language Support

Python is our glue and prototyping language, but we support many languages via LCM interop.
