# Quickstart

This quickstart gets dimOS running on your laptop. You install it, then play back a recorded Unitree Go2 session and watch the robot map and navigate an office in a live visualization. You do not need a robot or a GPU for this.

When you are ready for more, the same install works with physics simulation, a real robot, or an LLM agent you can talk to.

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

Before downloading a recording, check that the activated Python environment
can store and read two IMU messages in memory. This example uses main
(`389692364c`, Python 3.14). For PyPI 0.0.16 use Python 3.12.

```bash skip
python - <<'PY'
from dimos.memory.store.memory import MemoryStore
from dimos.msgs.sensor_msgs.Imu import Imu

with MemoryStore() as store:
    imu = store.stream("imu", Imu)
    for t in (1.0, 2.0):
        imu.append(Imu(ts=t), ts=t)
    print([row.data.ts for row in imu])
PY
```

Expect `[1.0, 2.0]`. If Python reports `No module named 'dimos'`, run the
installer's activation command in this terminal. To try the same samples
on disk, see [Recording](/docs/usage/recording.md#inspecting-and-replaying).

The next step uses a separate Go2 recording, `go2_short`
([dataset revision](https://github.com/dimensionalOS/dimos/blob/389692364c52763e9bb360c2bc22d5f5d66bf50c/data/.lfs/go2_short.db.tar.gz)).

dimOS applications are launched from **blueprints**. A blueprint is a ready to run bundle of modules that you start by name with `dimos run`. The `--replay` flag feeds it recorded sensor data instead of connecting to a robot:

```bash
dimos --replay run unitree-go2
```

**What you should see:** a [Rerun](https://rerun.io) visualization window opens, and after a short wait it fills with the robot's camera feed, a LiDAR point cloud, and a map of an office being built up as the robot navigates through it, with its planned path drawn on top.

!!! note

    On the first run, roughly **75 MB** of recorded session data is downloaded before anything appears, so the Rerun window may stay black for a minute or two. That is normal. If it stays black well beyond the download, check the terminal output for errors.


Congratulations, you have a full dimOS navigation stack running on recorded data. Everything below is optional and independent, so pick whichever branch matches your goal.

## Next steps

### Simulation (MuJoCo)

The installer's default extras include `sim`. To run a physics simulation, pass `--simulation`:

```bash
dimos --simulation run unitree-go2    # quadruped
dimos --simulation run unitree-g1     # humanoid
```

!!! note

    The first run downloads any missing simulation data, including the Unitree robot meshes
    (about 19 MB compressed). Once the data is cached, both simulations can start offline.

### Real robot

With a Unitree Go2 on the same network, point dimOS at its IP address and drop the `--replay` flag:

```bash
export ROBOT_IP=<YOUR_ROBOT_IP>
dimos run unitree-go2
```

!!! warning

    Before driving real hardware, read the [Unitree Go2 platform guide](/docs/platforms/quadruped/go2/index.md). It covers network setup, latency, time sync, and the safety habits that keep you and the robot out of trouble. Do not skip it.


### LLM agent

The agentic blueprints add an LLM agent that controls the robot through natural language. The default agent uses OpenAI's `gpt-4o`, so you need an `OPENAI_API_KEY` in your environment before starting it. Other providers and local models are covered in the [agents guide](/docs/capabilities/agents/index.md).

```bash
export OPENAI_API_KEY=<YOUR_KEY>
dimos --simulation run unitree-go2-agentic --daemon   # run in the background
dimos agent-send "explore the room"                   # talk to the agent
```

Every robot skill is also exposed over MCP, which means external tools and coding agents can call them directly:

```bash
dimos mcp list-tools
dimos mcp call move_to --arg x=0.5 --arg relative=true
```

To connect a coding agent such as Claude Code, Codex, or Cursor to those skills, see the [MCP server README](/dimos/agents/mcp/README.md).

Manage the background run with `dimos status`, `dimos log -f`, and `dimos stop`. The full command reference is in the [CLI guide](/docs/usage/cli.md).

### Cockpit in the browser

Add `--local-relay` to see the camera and the map in your browser and drive the robot with the keyboard. It needs the `web` extra:

```bash
uv pip install 'dimos[base,unitree,web]'
dimos --replay run unitree-go2 --local-relay
```

The page opens at `http://127.0.0.1:7780/`. The [web guide](/docs/web/index.md) covers the cockpit, the web SDK for pages of your own, and hosting a relay so a robot can be reached from anywhere.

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
