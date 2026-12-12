# Quickstart

This quickstart gets dimOS running on your laptop. You install it, then play back a recorded Unitree Go2 session and watch the robot map and navigate an office in a live visualization. You do not need a robot or a GPU for this.

When you are ready for more, the same install works with physics simulation, a real robot, or an LLM agent you can talk to.

Prefer a graphical interface? The [dimOS Desktop demo and installer](https://github.com/dimensionalOS/dimos-desktop-releases) show how to pick a robot and launch a simulation in your browser.

## Before you begin

You need a machine running **Ubuntu 22.04 or newer** or **macOS 15 or newer**, with about **10 GB of free disk**, and **16 GB of RAM**. A GPU is only required later for perception and AI features, so any reasonably modern laptop can run this quickstart.

The full hardware matrix, including tested configurations and Jetson boards, is on the [system requirements](/docs/requirements.md) page.

If you use a coding agent such as Claude Code or OpenClaw, point it at the repository's [AGENTS.md](https://github.com/dimensionalOS/dimos/blob/main/AGENTS.md) so it understands the codebase conventions.

## Install dimOS

The installer script walks you through the whole setup interactively. It installs the system packages dimOS needs (such as git-lfs and portaudio), installs the [uv](https://docs.astral.sh/uv/) Python package manager if you don't have it, creates a virtual environment, and installs dimOS into it with the extras you choose.

```bash
curl -fsSL https://raw.githubusercontent.com/dimensionalOS/dimos/main/scripts/install.sh | bash
```

If you prefer to read the script before running it, it lives at [scripts/install.sh](https://github.com/dimensionalOS/dimos/blob/main/scripts/install.sh) in the repository.

When the installer finishes, follow its activation command and continue to [Run your first replay](#run-your-first-replay). Python is installed automatically if needed.

See [installation](/docs/installation/index.md) for library/developer modes, platform support, and extras.

## Run your first replay

dimOS applications are launched from **blueprints**. A blueprint is a ready to run bundle of modules that you start by name with `dimos run`. The `--replay` flag feeds it recorded sensor data instead of connecting to a robot:

```bash
dimos --replay run unitree-go2
```

**What you should see:** a [Rerun](https://rerun.io) visualization window opens, and after a short wait it fills with the robot's camera feed, a LiDAR point cloud, and a map of an office being built up as the robot navigates through it, with its planned path drawn on top.

!!! note

    On the first run, roughly **75 MB** of recorded session data is downloaded before anything appears, so the Rerun window may stay black for a minute or two. That is normal. If it stays black well beyond the download, check the terminal output for errors.


Congratulations, you have a full dimOS navigation stack running on recorded data. Press Ctrl+C in the terminal to stop the replay before trying another example.

Everything below is optional and independent. To drive the simulated Go2 with the keyboard, skip to [Cockpit in the browser](#cockpit-in-the-browser).

## Next steps

### Simulation (MuJoCo)

For a fresh setup with browser controls, use a new [developer checkout](/docs/installation/index.md#choose-a-mode). Pass `--mode dev --extras base,unitree,sim,web` to the installer and activate the new environment. This also avoids the `mjx_env` import error in Go2 simulation with dimOS 0.0.16 and `playground` 1.1.0.

The installer's default extras include `sim`. To run a physics simulation, pass `--simulation`:

```bash
dimos --simulation run unitree-go2    # quadruped
dimos --simulation run unitree-g1     # humanoid
```

!!! note

    The first run downloads any missing simulation data, including the Unitree robot meshes
    (about 19 MB compressed). Once the data is cached, both simulations can start offline.

To save your own Go2 run, stop the simulation with Ctrl+C and restart it with `dimos --record --simulation run unitree-go2`. Copy the `memory.db` path printed after `Recording to`. When you finish, press Ctrl+C and use that path to [inspect and replay the recording](/docs/usage/recording.md#inspecting-and-replaying).

### Real robot

With a Unitree Go2 on the same network, point dimOS at its IP address and drop the `--replay` flag:

```bash
export ROBOT_IP=<YOUR_ROBOT_IP>
dimos run unitree-go2
```

!!! warning

    Before driving real hardware, read the [Unitree Go2 platform guide](/docs/platforms/quadruped/go2/index.md). It covers network setup, latency, time sync, and the safety habits that keep you and the robot out of trouble. Do not skip it.


### LLM agent

The Go2 example below uses OpenAI and needs `OPENAI_API_KEY`. To check which model your installation uses, run `dimos --simulation run unitree-go2-agentic --help` and look for `--agent.model`. See the [agents guide](/docs/capabilities/agents/index.md) for other providers and local models.

```bash
export OPENAI_API_KEY=<YOUR_KEY>
dimos --simulation run unitree-go2-agentic --daemon   # run in the background
dimos agent-send "explore the room"                   # talk to the agent
```

`agent-send` confirms that the message was published. Follow the agent's tool calls with `dimos log -f` and check the simulated robot's position to see what happened.

Every robot skill is also exposed over MCP, which means external tools and coding agents can call them directly:

```bash
dimos mcp list-tools
dimos mcp call move_to --arg x=0.5 --arg relative=true
```

To connect a coding agent such as Claude Code, Codex, or Cursor to those skills, see the [MCP server README](/dimos/agents/mcp/README.md).

Manage the background run with `dimos status`, `dimos log -f`, and `dimos stop`. The full command reference is in the [CLI guide](/docs/usage/cli.md).

### Cockpit in the browser

Use simulation to drive the Go2. Replay follows the recorded route even when you press the keys. You need the `sim` and `web` extras. See [Simulation](#simulation-mujoco) for setup and the dimOS 0.0.16 workaround.

```bash
dimos --simulation run unitree-go2 --local-relay
```

At `http://127.0.0.1:7780/`, click the [teleop panel](/docs/web/cockpit.md#keyboard-teleop) to arm it. Hold **W** briefly and watch the robot move on the map. Release **W** to stop and press **Esc** to disarm.

The [web guide](/docs/web/index.md) covers the cockpit, the web SDK for pages of your own, and hosting a relay so a robot can be reached from anywhere.

## More blueprints to try

| Command | What it does |
| --- | --- |
| `dimos --replay run unitree-go2` | Quadruped navigation replay with SLAM, costmap, and A-star planning |
| `dimos --replay --replay-db go2_bigoffice run unitree-go2-memory` | Quadruped spatial memory replay |
| `dimos --simulation run unitree-go2-agentic` | Quadruped LLM agent plus MCP server in simulation (needs `OPENAI_API_KEY`) |
| `dimos --simulation run unitree-g1` | Humanoid in MuJoCo simulation |
| `dimos --replay run drone-basic` | Drone video and telemetry replay |
| `dimos --replay run drone-agentic` | Drone with an LLM agent and flight skills, replayed |
| `dimos run demo-camera` | Webcam demo, no robot needed |
| `dimos run keyboard-teleop-xarm7 --choice arm=mock` | Keyboard teleop with a mock xArm7 (needs the `manipulation` extra) |
| `dimos --simulation run unitree-go2-agentic-ollama` | Quadruped agent using a local LLM (needs Ollama running via `ollama serve`) |

To learn how blueprints are composed, or to write your own, see the [blueprints guide](/docs/usage/blueprints.md).

## What next?

<div class="grid cards" markdown>

-   [**Add an LLM agent**](/docs/capabilities/agents/index.md)

    Natural language control, agent configuration, and MCP-exposed skills.

-   [**Pick your platform**](/docs/platforms/quadruped/go2/index.md)

    Hardware support and bring-up guides for the Go2 quadruped and G1 humanoid.

-   [**Core concepts**](/docs/usage/index.md)

    Modules, streams, and blueprints, the building blocks behind every workflow.

-   [**Capabilities**](/docs/capabilities/navigation/index.md)

    Navigation, perception, spatial memory, and manipulation in depth.

</div>
