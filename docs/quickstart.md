# Quickstart

This quickstart gets dimOS running on your laptop. You install it, then play back a recorded Unitree Go2 session and watch the robot map and navigate an office in a live visualization. You do not need a robot or a GPU for this.

When you are ready for more, the same install works with physics simulation, a real robot, or an LLM agent you can talk to.

## Before you begin

You need a machine running **Ubuntu 22.04 or newer** or **macOS 15 or newer on Apple Silicon**, with about **10 GB of free disk**, and **16 GB of RAM**. A GPU is only required later for perception and AI features, so any reasonably modern laptop can run this quickstart.

The full hardware matrix, including tested configurations and Jetson boards, is on the [system requirements](/docs/requirements.md) page.

On Apple Silicon, you can [read a recorded Go2 camera frame in Python](/docs/installation/osx.md#read-a-go2-camera-frame) before installing the full stack.

If you use a coding agent such as Claude Code or OpenClaw, point it at the repository's [AGENTS.md](https://github.com/dimensionalOS/dimos/blob/main/AGENTS.md) so it understands the codebase conventions.

## Install dimOS

The installer script walks you through the whole setup interactively. It installs the system packages dimOS needs (such as git-lfs and portaudio), installs the [uv](https://docs.astral.sh/uv/) Python package manager if you don't have it, creates a virtual environment, and installs dimOS into it.

```bash
curl -fsSL https://raw.githubusercontent.com/dimensionalOS/dimos/main/scripts/install.sh | bash
```

If you prefer to read the script before running it, it lives at [scripts/install.sh](https://github.com/dimensionalOS/dimos/blob/main/scripts/install.sh) in the repository.

In **Library** mode, select **Unitree (Go2, G1, B1)** when the installer asks which robot platforms you’ll use. The replay needs the Go2 software, not a physical robot. **Developer** mode already includes it.

When the installer finishes, follow its activation command and continue to [Run your first replay](#run-your-first-replay). Python is installed automatically if needed.

See [installation](/docs/installation/index.md) for library and developer modes and platform support. [What to install](/docs/installation/packages.md) says what the AppImage, a checkout and the `dimos-*` packages each give you.

## Run your first replay

dimOS applications are launched from **blueprints**. A blueprint is a ready to run bundle of modules that you start by name with `dimos run`. The `--replay` flag feeds it recorded sensor data instead of connecting to a robot:

```bash
dimos --replay run unitree-go2
```

**What you should see:** a [Rerun](https://rerun.io) visualization window opens, and after a short wait it fills with the robot's camera feed, a LiDAR point cloud, and a map of an office being built up as the robot navigates through it, with its planned path drawn on top.

!!! note

    On the first run, roughly **75 MB** of recorded session data is downloaded before anything appears, so the Rerun window may stay black for a minute or two. That is normal. If it stays black well beyond the download, check the terminal output for errors.

Replay runs the navigation stack on a fixed recording. To send commands that move a virtual robot, try [MuJoCo](#simulation-mujoco). To send natural-language instructions, try the [LLM agent](#llm-agent) in simulation.

## Read replay data from Python

Leave the replay running. Open a second terminal in the same directory and activate the same Python environment. Save this as `read_replay.py` and run `python read_replay.py`.

```python skip
from dimos import Dimos

app = Dimos.connect()
try:
    print(app.peek_stream("color_image", timeout=5.0))
finally:
    app.stop()
```

This prints information about one recorded camera frame. Change `color_image` to `odom` and run it again to print a pose from the odometry stream. If you see `None`, no frame or pose arrived within five seconds. Try again while the recording is playing. Press Ctrl+C in the replay terminal when you're done. See the [Python API](/packages/dimos-core/docs/usage/python-api.md#peeking-streams) for more ways to inspect streams.

## Next steps

[Search a Go2 recording by text](/packages/dimos-core/docs/capabilities/memory/index.md) in Python and plot where the camera was for each match.

### Simulation (MuJoCo)

A checkout includes the simulation. So does library mode with the installer's default extras. To try the Go2 in MuJoCo:

```bash
dimos --simulation run unitree-go2
```

For the G1, run `dimos list` in the active environment to choose the simulation blueprint:

- If `unitree-g1-sim` is listed (as in dimOS 0.0.16.post1), use `dimos --simulation run unitree-g1-sim`. That release's `unitree-g1` does not support simulation.
- On `main`, the separate `-sim` blueprint is gone. Use `dimos --simulation run unitree-g1` to select MuJoCo.

!!! note

    The first run downloads any missing simulation data, including the Unitree robot meshes
    (about 19 MB compressed). Once the data is cached, both simulations can start offline.

To [control a simulated Go2 from your own Python agent](/packages/dimos-unitree/docs/platforms/quadruped/go2/python-agent.md), try a one-meter walk and describe the view with a local model.

### Real robot

With a Unitree Go2 on the same network, point dimOS at its IP address and drop the `--replay` flag:

```bash
export ROBOT_IP=<YOUR_ROBOT_IP>
dimos run unitree-go2
```

!!! warning

    Before driving real hardware, read the [Unitree Go2 platform guide](/packages/dimos-unitree/docs/platforms/quadruped/go2/index.md). It covers network setup, latency, time sync, and the safety habits that keep you and the robot out of trouble. Do not skip it.


### LLM agent

Using Claude Code, Codex or Gemini in Antigravity? [Test a Python skill on a simulated Go2 camera image over MCP](/packages/dimos-agents/docs/capabilities/agents/robot-camera.md) without starting the built-in agent.

The `unitree-go2-agentic` blueprint pairs the built-in `Agent` with `McpServer` for natural-language control. Set `OPENAI_API_KEY` for the default model or [choose another provider or a local model](/packages/dimos-agents/docs/capabilities/agents/index.md#models). To test skills without an LLM or robot, try the [standalone MCP example](/packages/dimos-agents/docs/capabilities/agents/index.md#mcp) instead.

```bash
export OPENAI_API_KEY=<YOUR_KEY>
dimos --simulation run unitree-go2-agentic --daemon   # run in the background
dimos agent-send "explore the room"                   # talk to the agent
```

External clients can also call skills directly. With only the simulated Go2 running, list the tools first, then call `move_to` without asking the LLM:

```bash
dimos mcp list-tools
dimos mcp call move_to --arg x=0.5 --arg relative=true
```

To connect a coding agent such as Claude Code, Codex, or Cursor to those skills, see the [MCP server README](/packages/dimos-agents/python/dimos/agents/mcp/README.md).

Manage the background run with `dimos status`, `dimos log -f`, and `dimos stop`. The full command reference is in the [CLI guide](/packages/dimos-core/docs/usage/cli.md).

### Cockpit in the browser

Add `--local-relay` to view the replay in your browser.

```bash
dimos --replay run unitree-go2 --local-relay
```

A checkout has what this needs. dimOS 0.0.16.post1 needs its `web` extra: `uv pip install 'dimos[base,unitree,web]'`.

The page opens at `http://127.0.0.1:7780/`. The [web guide](/packages/dimos-web/docs/web/index.md) covers the cockpit, the web SDK for pages of your own, and hosting a relay so a robot can be reached from anywhere.

## More blueprints to try

| Command | What it does |
| --- | --- |
| `dimos --replay run unitree-go2` | Quadruped navigation replay with SLAM, costmap, and A-star planning |
| `dimos --simulation run unitree-go2-agentic` | Quadruped LLM agent plus MCP server in simulation (needs `OPENAI_API_KEY`) |
| `dimos --simulation run unitree-g1` | G1 on `main`. See [Simulation](#simulation-mujoco) for the release command. |
| `dimos --replay run drone-basic` | Drone video and telemetry replay |
| `dimos --replay run drone-agentic` | Drone with an LLM agent and flight skills, replayed |
| `dimos run demo-camera` | Webcam demo, no robot needed |
| `dimos run oak-camera-vis` | Luxonis OAK-D colour and depth in Rerun |
| `dimos run keyboard-teleop-xarm7 --choice arm=mock` | Keyboard teleop with a mock xArm7 |
| `dimos --simulation run unitree-go2-agentic-ollama` | Quadruped agent using a local LLM (needs Ollama running via `ollama serve`) |

A checkout runs all of these. dimOS 0.0.16.post1 has no `oak-camera-vis`. It needs its `drone` extra for the drone replays. For the xArm7 it needs its `manipulation` extra, and the command takes no `--choice`.

To learn how blueprints are composed, or to write your own, see the [blueprints guide](/packages/dimos-core/docs/usage/blueprints.md).

## What next?

<div class="grid cards" markdown>

-   [**Add an LLM agent**](/packages/dimos-agents/docs/capabilities/agents/index.md)

    Natural language control, agent configuration, and MCP-exposed skills.

-   [**Pick your platform**](/packages/dimos-unitree/docs/platforms/quadruped/go2/index.md)

    Hardware support and bring-up guides for the Go2 quadruped and G1 humanoid.

-   [**Core concepts**](/packages/dimos-core/docs/usage/index.md)

    Modules, streams, and blueprints, the building blocks behind every workflow.

-   [**Capabilities**](/packages/dimos-navigation/docs/capabilities/navigation/index.md)

    Navigation, perception, spatial memory, and manipulation in depth.

</div>
