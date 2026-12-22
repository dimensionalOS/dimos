# Dimensional AGENTS.md

## What is dimOS

The agentic operating system for generalist robotics. `Modules` communicate via typed streams over Zenoh, LCM, ROS2, DDS, or other transports. `Blueprints` compose modules into runnable robot stacks. `Skills` give agents the ability to execute physical on-hardware functions like `takeoff()`, `follow_object()`, or `move_to()`.

---

## Before changing code

If you are a coding agent working on this dimos codebase, our coding agent focused docs are at `docs/coding-agents/index.md`

- **Read `docs/coding-agents/code-quality-rules.md` before writing code.** Its rules come from problems that keep coming back in review. For Python tests, follow `.agents/skills/python-unit-tests/SKILL.md`.
- **The person who opens the PR must understand it.** They must be able to explain in their own words what it does and how it fits into the rest of the system (`CONTRIBUTING.md`, `AI_POLICY.md`); if they cannot, it is not ready.
- **Match the PR to its weight.** Small, safe fixes can go straight to a PR, anything non-trivial maps to an accepted issue first, and core architecture changes start as a discussion. Unscoped PRs may sit unreviewed or be closed.
- **Test in simulation or replay before hardware.** For a change that can move a robot, the PR says which robot and firmware it ran on and what happened, or that it was not tested on hardware.
- **Run `uv run pytest` and pre-commit before pushing.** Every push triggers about an hour of CI.

Adding a robot arm: follow `packages/dimos-manipulation/docs/capabilities/manipulation/adding_a_custom_arm.md`. The arms are in `packages/dimos-arms/`.

---

## Quick Start

```bash
# Preview the setup: prints each step, installs nothing, needs no terminal
bash scripts/install.sh --mode dev --project-dir . --dry-run

# Set up the current checkout, including test and lint dependencies
bash scripts/install.sh --mode dev --project-dir .

# Without a terminal the command above stops ("no terminal available"). --non-interactive takes every
# default, including apt or brew system packages (Nix on other Linux distributions), Linux sysctl and
# memlock limits, and a 60 s Go2 replay. --no-sysctl and --skip-tests leave out the last two.
bash scripts/install.sh --mode dev --project-dir . --non-interactive --no-sysctl --skip-tests

# With the system packages in place, a plain sync installs every package
uv sync
# The few libraries it leaves out are extras of the application: cuda, dds, scene, spot, yolo
uv sync --package app --extra cuda --inexact

# List all runnable blueprints
dimos list
dimos run unitree-go2 --help                    # its settings, without starting it

# --- Go2 quadruped ---
dimos --replay run unitree-go2                  # perception + mapping, replay data
dimos --replay run unitree-go2 --daemon         # same, backgrounded
dimos --replay run unitree-go2-agentic          # + LLM agent (gpt-5.6-luna) + skills + MCP server
dimos run unitree-go2-agentic --robot-ip 192.168.123.161  # real Go2 hardware

# --- G1 humanoid ---
dimos --simulation run unitree-g1   # G1 in MuJoCo sim (GR00T whole-body control)
dimos run unitree-g1                # real G1 hardware (on the G1, needs the dds extra of dimos-unitree)

# --- Inspect & control ---
dimos status
dimos shell            # IPython attached to all module RPCs (no MCP required)
dimos log              # last 50 lines, human-readable
dimos log -f           # follow/tail in real time
dimos agent-send "say hello"
dimos stop             # graceful SIGTERM → SIGKILL
dimos restart          # stop + re-run with same original args
```

By default, `--replay` downloads `go2_short` from the public `dimos-data` bucket once and reuses it from `~/.cache/dimos/data`. Use `--replay-db` to select another recording.
Before running a real Go2, follow `packages/dimos-unitree/docs/platforms/quadruped/go2/setup.md` to connect it and find its IP.

### Blueprint quick-reference

| Blueprint | Robot | Hardware | Agent | MCP server | Notes |
|-----------|-------|----------|-------|------------|-------|
| `unitree-go2-agentic` | Go2 | real | via Agent | ✓ | McpServer live |
| `unitree-g1` | G1 | real / sim | — | — | Onboard DDS + nav on G1; GR00T whole-body control with `--simulation` |
| `xarm-grasp-agent` | xArm | real | gpt-5.6-luna | ✓ | Manipulation + perception + agent |
| `xarm-perception-sim-agent` | xArm | sim | gpt-5.6-luna | ✓ | Manipulation + perception + agent, sim |
| `xarm7-planner-coordinator` | xArm7 | real | — | — | Trajectory planner coordinator |
| `teleop-webxr-xarm7` | xArm7 | real | — | — | WebXR teleop |
| `dual-xarm6-planner-coordinator` | xArm6×2 | mock | — | — | Dual-arm motion planner |

Run `dimos list` for the full list.

Do not `pip install dimos`. That is 0.0.16.post1, the last release that was one package. The whole system is this checkout, and the libraries are the `dimos-*` packages below `packages/`. See `docs/installation/packages.md`.

---

## Tools available to you (MCP)

**MCP only works if the blueprint includes `McpServer`.** E.g.: `unitree-go2-agentic`.

```bash
# Start the MCP-enabled blueprint first:
dimos --replay run unitree-go2-agentic --daemon

# Then use MCP tools:
dimos mcp list-tools                                              # all available skills as JSON
dimos mcp call server_status                                      # read-only: cannot move the robot
dimos mcp call move_to --arg x=0.5 --arg relative=true            # call by key=value args
dimos mcp call move_to --json-args '{"x": 0.5, "relative": true}' # call by JSON
dimos mcp status      # PID, module list, skill list
dimos mcp modules     # module → skills mapping

# Send a message to the running agent (also needs McpServer):
dimos agent-send "walk forward 2 meters then wave"
```

The MCP server runs at `http://localhost:9990/mcp` (`McpServerConfig.port`).

To connect a coding agent (Claude Code, Codex, Cursor, …) to it, see `packages/dimos-agents/python/dimos/agents/mcp/README.md`.

### Adding McpServer to a blueprint

`McpServer.blueprint()` serves the `@skill` methods of every module in the blueprint. It needs no `Agent`.

```python
from dimos.agents.mcp.mcp_server import McpServer
from dimos.agents.skills.demo_calculator_skill import DemoCalculatorSkill
from dimos.core.coordination.blueprints import autoconnect

calculator_server = autoconnect(
    DemoCalculatorSkill.blueprint(), # skill container with sum_numbers(n1, n2)
    McpServer.blueprint(), # HTTP MCP server — exposes all @skill methods on port 9990
)
```

Add `Agent.blueprint()` when the stack also needs the LLM agent. By default it fetches its tools from the `McpServer` in the blueprint and has none without one.

Reference: `packages/dimos-unitree/python/dimos/robot/unitree/go2/blueprints/agentic/unitree_go2_agentic.py`

---

## Repo Structure

```
packages/dimos-core/         # The dimos-core package
├── docs/                    # The pages about core, on the site at their path below this folder
│   ├── usage/modules.md         # ← Module system deep dive
│   ├── usage/blueprints.md      # Blueprint composition guide
│   ├── usage/configuration.md   # GlobalConfig + Configurable pattern
│   └── usage/cli.md             # CLI usage, adding blueprints
├── msgs/                    # Message definitions (.lcm), the source of dimos.msgs.raw
├── crates/                  # Rust module SDK and memory recorder
└── python/dimos/            # Imported as dimos.*, like the files of every package
    ├── core/                    # Module system, blueprints, workers, transports
    │   ├── module.py            # Module base class, In/Out streams
    │   ├── core.py              # @rpc decorator
    │   ├── stream.py            # In[T], Out[T], Transport[T]
    │   ├── transport.py         # Zenoh/LCM/ROS/DDS/Jpeg transports
    │   ├── coordination/
    │   │   ├── blueprints.py           # Blueprint, autoconnect()
    │   │   ├── module_coordinator.py   # Deploy + lifecycle orchestration
    │   │   ├── python_worker.py        # Forkserver workers + Actor IPC
    │   │   └── worker_manager*.py      # Worker pool protocol + Python implementation
    │   ├── global_config.py     # GlobalConfig (env vars, CLI flags, .env)
    │   ├── packages.py          # Names the package to install when an import fails
    │   └── run_registry.py      # Per-run tracking + log paths
    ├── cli/                     # `dimos` CLI entry point (typer), core's commands + TUI tools (spy, dtop)
    ├── protocol/                # Pub/sub, RPC and TF over the transports
    ├── memory/                  # Recording, replay and stores
    ├── msgs/                    # Message types (geometry_msgs, sensor_msgs, nav_msgs)
    ├── utils/                   # Logging, data loading
    ├── registry/core.py         # Core's auto-generated list (DO NOT EDIT MANUALLY)
    ├── robot/all_blueprints.py  # Merged view of the per-package lists in dimos/registry/
    └── agents/annotation.py     # @skill decorator. Core owns a few files in other packages' folders
packages/dimos-contracts/    # Spec protocols and value types that packages share, at the import paths of those packages
packages/dimos-<name>/       # The other public packages. Each has only the folders it needs
├── docs/                    # The pages about the package
├── crates/                  # Its Rust crates
└── python/dimos/            # One of these folders, and the package's list
    ├── agents/                  # dimos-agents, with stream/ for the audio
    │   ├── system_prompt.py         # Default Go2 system prompt
    │   ├── agent.py                 # Agent, the LangGraph LLM agent module
    │   ├── base_agent.py            # BaseAgent, the chat streams
    │   ├── mcp/                     # McpServer, McpAdapter
    │   └── skills/                  # NavigationSkillContainer, SpeakSkill, etc.
    ├── control/                 # Control loop, its tasks, calibration of arms
    ├── hardware/                # Camera, lidar, IMU and controller drivers
    ├── imitation/               # Demonstration recording, datasets, policies
    ├── manipulation/            # Motion planning, IK, grasping, pick and place
    ├── mapping/                 # Voxel maps, cost maps, SLAM, relocalization
    ├── models/                  # VLMs, embeddings, segmentation
    ├── navigation/              # Path planning, path following, frontier exploration
    ├── orchestration/           # Orchestrator, runs a workflow file
    ├── perception/              # Markers, tracking, 3D localization, spatial memory. dimos-models has the detectors here
    ├── robot/manipulators/      # dimos-arms. One folder per arm: xarm/, piper/, openyam/, openarm/, ...
    ├── robot/drone/             # dimos-drone. Drone implementations (MAVLink + DJI)
    │   ├── connection_module.py        # MAVLink connection
    │   ├── camera_module.py            # DJI video stream
    │   ├── drone_tracking_module.py    # Visual object tracking
    │   └── drone_visual_servoing_controller.py  # Visual servoing
    ├── robot/unitree/           # dimos-unitree. Unitree robot implementations (Go2, G1)
    │   ├── unitree_skill_container.py  # Go2 @skill methods
    │   ├── go2/                     # Go2 blueprints and connection
    │   └── g1/                      # G1 blueprints, connection, sim, skills
    ├── robot/<other>/           # dimos-robots: deeprobotics/ (M20), galaxea/ (R1 Pro), diy/ (Alfred), flowbase/, assembly/
    ├── simulation/              # MuJoCo worlds, simulated sensors, procedural scenes
    ├── teleop/                  # WebXR, phone, keyboard and hosted teleoperation
    ├── visualization/rerun/     # Rerun bridge
    ├── web/                     # cockpit() and the relay bridge. The relay itself is web/ at the root
    └── registry/<name>.py       # Auto-generated list (DO NOT EDIT MANUALLY)
packages/app/                # The application: private, requires every package. `uv sync` and the AppImage install it
├── docs/                    # The pages about the gateway, the evals, the cloud data and the Spot
└── python/
    ├── dimos/                   # Imported as dimos.*
    │   ├── registry/app.py          # Its auto-generated list (DO NOT EDIT MANUALLY)
    │   ├── codebase_checks/         # The checks on the repository: package boundaries, layout, role folders
    │   ├── cloud/  evals/  e2e_tests/  experimental/
    │   └── robot/                   # The registry generator and the tests that go over every blueprint
    └── experimental/gateway/    # The gateway that dimOS Desktop talks to
docs/                        # The pages about no single package
└── development/testing.md   # Fast/slow tests, pytest usage
pyproject.toml               # The workspace root: no code, only the dev groups, the resolver settings and the tool config
```

---

## Where new code goes

A new file goes below a folder named after what it defines. `dimos/<name>/` is the folder of its package below `packages/dimos-<name>/python/`, such as `packages/dimos-mapping/python/dimos/mapping/`. The root has no `dimos/` folder: a file there is read by nothing, and a check fails it.

| The file defines | It goes in |
|---|---|
| A `Module` subclass | `dimos/<name>/modules/` |
| A blueprint | `dimos/<name>/blueprints/` |
| A Spec protocol | `dimos/<name>/protocols/` |
| A CLI command | `dimos/<name>/subcommands/` |

- Most existing files are older than this rule and stay where they are. Do not take their place as the model for a new file.
- Helpers, algorithms and types have no role folder. A test sits next to its code.
- Do not make a role folder next to a file of its name, such as `blueprints/` next to `blueprints.py`. Python imports the file, not the folder. The check names the folder to use.
- `pytest packages/app/python/dimos/codebase_checks/test_role_folders.py` fails a new file that breaks the rule. Do not add the file to `role_folders_exceptions.txt`.
- Details: [role folders](/docs/development/packages.md#role-folders).

---

## Architecture

### Modules

Autonomous subsystems. Communicate via `In[T]`/`Out[T]` typed streams. Run in forkserver worker processes.

```python
from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.msgs.std_msgs.Int32 import Int32

class Doubler(Module):
    number: In[Int32]
    doubled: Out[Int32]

    async def handle_number(self, msg: Int32) -> None:
        self.doubled.publish(Int32(data=2 * msg.data))
```

- `async def handle_<input>` is subscribed when the module starts and disposed when it stops. While it runs, newer messages replace the pending one, so a slow handler skips messages. A plain `def handle_<input>` raises `TypeError` at start.
- For a synchronous callback, subscribe in `start()` and register the unsubscribe function so `stop()` disposes it: `self.register_disposable(Disposable(self.number.subscribe(callback)))`, with `Disposable` from `reactivex.disposable`.
- **Keep `@rpc` on an override of `start()` or `stop()`, and call `super()`.** Without `@rpc` the module's `start()` fails at deploy time (`packages/app/python/dimos/codebase_checks/test_rpc_overrides.py` catches it), and without `super().start()` no `handle_<input>` is bound.

### Blueprints

Compose modules with `autoconnect()`, which returns a `MetaBlueprint`. Call
`.solidify()` to resolve any `ChoiceAtom`s into a concrete `Blueprint`, or
`.build(choices=...)` to resolve and build directly. Streams auto-connect by
`(name, type)` matching. The CLI resolves choices using repeatable `--choice NAME=OPTION` flags.

```python
from dimos.core.coordination.blueprints import autoconnect

my_blueprint = autoconnect(Doubler.blueprint())
```

**Do no work at import time in a blueprint file: no subprocesses, viewers, model parsing or network.** The import also runs on `dimos run <blueprint> --help` and in `packages/app/python/dimos/robot/test_all_blueprints.py`, which loads every registered blueprint.

To run a blueprint directly from Python:

```python
from dimos.core.coordination.module_coordinator import ModuleCoordinator

# build() deploys all modules into forkserver workers and wires streams
# loop() blocks the main thread until stopped (Ctrl-C or SIGTERM)
# The workers import this script again, so build under the __main__ guard
if __name__ == "__main__":
    ModuleCoordinator.build(my_blueprint).loop()
```

For in-repo DimOS blueprints, expose a module-level variable in a file below a `blueprints/` folder for `dimos run` to find it and add it to the built-in registry by running `pytest packages/app/python/dimos/robot/test_all_blueprints_generation.py`. External packages should not edit the files in `dimos/registry/`; expose runnable blueprints through installed Python package entry points in the `dimos.blueprints` group.

### GlobalConfig

Shared runtime config. Values cascade: defaults → blueprint → JSON config → `.env` → env vars → CLI flags. Env vars use uppercase field names (transport also accepts `DIMOS_TRANSPORT`). Key fields: `robot_ip`, `simulation`, `replay`, `viewer`, `n_workers`. Module-specific settings belong on module configs; use `--module.field` after the blueprint name or `MODULE__FIELD` in the environment.

### Transports

- **ZenohTransport**: Default. Typed messages with LCM encoding over Zenoh.
- **pZenohTransport**: CBOR-encoded Zenoh for Python values without an LCM form.
- **LCMTransport**: Opt-in legacy backend. Multicast UDP.
- **pLCMTransport**: CBOR-encoded LCM for Python values without an LCM form.
- **ROSTransport**: ROS topic bridge — interop with ROS nodes (`packages/dimos-core/python/dimos/core/transport.py`).
- **DDSTransport**: DDS pub/sub. `DDS_AVAILABLE` reports whether cyclonedds is installed, and cyclonedds is imported only when a `DDSTransport` is constructed. Install with `uv sync --package dimos-core --extra dds --inexact` (`packages/dimos-core/python/dimos/protocol/pubsub/impl/ddspubsub.py`).

---

## CLI Reference

### Global flags

Every `GlobalConfig` field is a CLI flag: `--robot-ip`, `--simulation [mujoco|dimsim]` (bare `--simulation` means `mujoco`), `--replay/--no-replay`, `--viewer {rerun|none}`, `--n-workers`, etc. Flags override `.env` and env vars.

### Core commands

| Command | Description |
|---------|-------------|
| `dimos run <blueprint> [--daemon]` | Start a blueprint; `dimos run <blueprint> --help` lists its settings without starting it |
| `dimos shell` | Open an attached IPython session for live module/RPC discovery and calls |
| `dimos status` | Show running instance (run ID, PID, blueprint, uptime, log path) |
| `dimos stop [--force]` | SIGTERM → SIGKILL after 30s; `--force` = immediate SIGKILL |
| `dimos restart [--force]` | Stop + re-exec with original args |
| `dimos list` | List all non-demo blueprints |
| `dimos show-config` | Print resolved GlobalConfig values |
| `dimos cache clean [--yes] [--force]` | Remove dimOS caches; preserve robot Git work unless forced |
| `dimos log [-f] [-n N] [--json] [-r <run-id>]` | View per-run logs |
| `dimos graph <blueprint> [--rpc]` | Render the blueprint's modules and streams to `<blueprint>.svg`; `--rpc` adds RPC links |
| `dimos spy` | Topics, rates and sizes across all transports |
| `dimos mcp list-tools / call / status / modules` | MCP tools (requires McpServer in blueprint) |
| `dimos agent-send "<text>"` | Send text to the running agent via MCP (requires McpServer in blueprint) |
| `dimos lcmspy / agentspy / humancli / top` | Debug/diagnostic tools |
| `dimos topic echo <topic> / send <topic> <expr>` | Topic pub/sub on the active transport |
| `dimos rerun-bridge` | Launch Rerun visualization standalone |

Log files: `logs/<run-id>/main.jsonl` under the checkout when running from a Git clone, `~/.local/state/dimos/logs/<run-id>/main.jsonl` for an installed package
Run registry: `~/.local/state/dimos/runs/<run-id>.json`

---

## Agent System

### The `@skill` Decorator

`packages/dimos-core/python/dimos/agents/annotation.py`. Sets `__rpc__ = True` and `__skill__ = True`.

- `@rpc` alone: callable via RPC, not exposed to LLM
- `@skill`: implies `@rpc` AND exposes method to the LLM as a tool. **Do not stack both.**
- `@skill(uses=["movement"])`: capabilities are exclusive. While one skill holds `"movement"`, the MCP server makes another skill that needs it wait, or refuses the call.
- `@skill(uses=[...], lifecycle="background")`: for a skill that returns while its work continues. It must call `start_tool` and later `stop_tool`, or its capabilities stay held and every other skill that needs them is refused.

#### Schema generation rules

| Rule | What happens if you break it |
|------|------------------------------|
| **Docstring is mandatory** | `ValueError` at startup: `McpServer` cannot collect the skills, so the whole blueprint exits before serving any |
| **Type-annotate every param** | Missing annotation → no `"type"` in schema — LLM has no type info |
| **Return `str`** (or an object with `agent_encode()`, e.g. `SkillResult`) | Other values are `str()`-ified — a `None` return reaches the agent as the literal string `"None"` |
| **Full docstring verbatim in `description`** | Keep `Args:` block concise — it appears in every tool-call prompt |

Prefer simple param types: `str`, `int`, `float`, `bool`, `list[str]`, `list[float]`. Nested types work — the schema comes from pydantic — but keep them shallow.

#### Minimal correct skill

```python
from dimos.agents.annotation import skill
from dimos.core.core import rpc
from dimos.core.module import Module

class MySkillContainer(Module):
    @rpc
    def start(self) -> None:
        super().start()

    @rpc
    def stop(self) -> None:
        super().stop()

    @skill
    def move(self, x: float, duration: float = 2.0) -> str:
        """Move the robot forward or backward.

        Args:
            x: Forward velocity in m/s. Positive = forward, negative = backward.
            duration: How long to move in seconds.
        """
        return f"Moving at {x} m/s for {duration}s"

my_skill_container = MySkillContainer.blueprint()
```

### System Prompts

| Robot | File | Variable |
|-------|------|----------|
| Go2 (default) | `packages/dimos-agents/python/dimos/agents/system_prompt.py` | `SYSTEM_PROMPT` |
| xArm | `packages/dimos-arms/python/dimos/robot/manipulators/common/agent_prompts.py` | `MANIPULATION_AGENT_SYSTEM_PROMPT` |
| Drone | `packages/dimos-drone/python/dimos/robot/drone/blueprints/agentic/drone_agentic.py` | `DRONE_SYSTEM_PROMPT` |


### RPC Wiring

To call methods on another module, declare a `Spec` Protocol and annotate an attribute with it. The blueprint injects the matching module at build time — fully typed, no strings, fails at build time (not runtime) if no match is found.

```python
from typing import Protocol
from dimos.agents.annotation import skill
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.spec.utils import Spec

class FrameSpec(Spec, Protocol):
    def frame_name(self) -> str: ...

class BaseFrame(Module):
    @rpc
    def frame_name(self) -> str:
        return "base_link"

class FrameSkills(Module):
    _frame: FrameSpec   # injected by blueprint at build time

    @skill
    def report_frame(self) -> str:
        """Report the robot's base frame name."""
        return self._frame.frame_name()

frame_tools = autoconnect(BaseFrame.blueprint(), FrameSkills.blueprint())
```

If multiple modules match the spec, use `.remappings()` to resolve. Source: `packages/dimos-core/python/dimos/spec/utils.py`, `packages/dimos-core/python/dimos/core/coordination/blueprints.py`.

### Adding a New Skill

1. Pick the right container (robot-specific or `packages/dimos-agents/python/dimos/agents/skills/`). A new container is a module, so its file goes below a `modules/` folder.
2. `@skill` + mandatory docstring + type annotations on all params.
3. If it needs another module's RPC, use the Spec pattern.
4. Return a descriptive `str`, or a `SkillResult`.
5. Update the system prompt if the skill needs usage guidance — `packages/dimos-agents/python/dimos/agents/system_prompt.py`, or the robot-specific prompt.
6. Add `MySkillContainer.blueprint()` to the agentic blueprint's `autoconnect(...)`.

---

## Testing

```bash
# Fast tests (default)
uv run pytest

# Include slow tests (CI)
./bin/pytest-slow

# Single file
uv run pytest packages/dimos-core/python/dimos/core/coordination/test_blueprints.py -v

# One package
uv run pytest packages/dimos-mapping

# Mypy
uv run --group lint mypy  # no path: checks the files pyproject.toml lists, as CI does

# Check declared dependencies against each package's own pyproject.toml
app=packages/app/python
uv run --group lint deptry "$app/dimos" "$app/experimental" --config "$app/pyproject.toml"
for member in packages/dimos-*/python; do
    uv run --group lint deptry "$member/dimos" --config "$member/pyproject.toml"
done
```

`uv run pytest` excludes the `self_hosted`, `self_hosted_large`, `web_browser` and `native_e2e` markers. CI runs `self_hosted`-marked tests on the self-hosted runner only. End-to-end tests (`packages/app/python/dimos/e2e_tests/`, markers `web_browser` and `self_hosted_large`) run once a day in the `e2e` workflow, not per PR. See `docs/development/testing.md`.

CI also runs these checks on every PR; run the row for the code you changed before pushing:

| Changed area | Local check |
|--------------|-------------|
| `web/` | In `web/`, run `deno fmt --check`, `deno lint` and `deno install --frozen`. Run `deno task check` and `deno task test` in `web/` (relay and shared), `web/sdk/` and `web/cockpit/`. Then run `deno task build` in both `web/sdk/` and `web/cockpit/`. |
| TypeScript agent in `packages/dimos-agents/python/dimos/agents/` | Run `npm ci`, then `npm run check` (typecheck, tests, build) in that directory |
| Rust crates | `cargo fmt --all -- --check` from the repository root |

---

## Pre-commit & Code Style

Pre-commit runs on `git commit` once the hooks are installed with `pre-commit install` (`scripts/install.sh` does not install them). It runs Ruff, checks license headers and rejects tracked files under `data/`.

**Always activate the venv before committing:** `source .venv/bin/activate`

Code style rules:
- Imports at top of file. No inline imports unless circular dependency, or a heavy or optional dependency (say which in a comment).
- Use `requests` for HTTP (not `urllib`). Use `Any` (not `object`) for JSON values.
- Import `cv2`, `open3d` and `rerun` inside the function that uses them, or under `if TYPE_CHECKING:` for annotations. At module level they load a native library into every process that imports the module, including workers that never use it.
- The only `__init__.py` in the `dimos` namespace is `packages/dimos-core/python/dimos/__init__.py`. Subpackage initializers pull in imports nobody asked for.
- Import each name from the module that defines it, not from one that re-imports it. A deliberate re-export needs `# noqa: F401` or `from x import Y as Y`; without one, pre-commit's `ruff check --fix` deletes it as unused.
- No `__all__`: nothing here uses `from x import *`, so the list serves no purpose.
- Log with `logger = setup_logger()` from `dimos.utils.logging_config`, not `logging.getLogger`: a `logging.getLogger` logger has no handler, so its records never reach the run log that `dimos log` reads.
- No section-banner comments such as `# ==========` or `# --- Setup ---` in Python, YAML or Dockerfiles: if a file needs sections, the sections should be files.
- `uv run pytest` fails on the six rules above through the tests in `packages/app/python/dimos/codebase_checks/`. That folder has the rest, such as no bare `_ = ...` assignments and no `__new__` calls in tests.
- Prefix manual test scripts with `demo_` to exclude from pytest collection.
- Don't hardcode ports/URLs — use the owning module's configuration and shared constants.
- Type annotations required. Mypy strict mode.

---

## `dimos/registry/` is auto-generated

`dimos/registry/<package>.py` is generated by `test_all_blueprints_generation.py`, one file for each [package](/docs/development/packages.md) that owns in-repo built-in blueprints, modules or CLI commands. The file sits in its package: core's is `packages/dimos-core/python/dimos/registry/core.py`. `dimos.robot.all_blueprints` merges the files, so read `all_blueprints`, `all_modules` and `all_commands` from there. After adding or renaming built-in blueprints or command files:

```bash
pytest packages/app/python/dimos/robot/test_all_blueprints_generation.py
```

CI asserts the files are current. If one is stale, CI fails. Externally packaged blueprints are discovered from installed `dimos.blueprints` entry points and do not require regenerating these files.

### Adding a CLI command

A command is a file in the `subcommands/` folder of the package it belongs to. `packages/dimos-mapping/python/dimos/mapping/subcommands/map.py` is `dimos map`, and `packages/dimos-unitree/python/dimos/robot/unitree/subcommands/hardware/g1.py` is `dimos hardware g1`. The file defines `main`, a command function, or `app`, a Typer app. Add the file, then run the generator above. Do not register it in `packages/dimos-core/python/dimos/cli/dimos.py`: that file holds only the commands of core, and a test fails on anything else. See [CLI commands](/docs/development/packages.md#cli-commands).

---

## Git Workflow

- **Branch names are `<who>/<type>/<topic>`**, e.g. `paul/feat/add-3d-map`. `who` is any identifier that makes the owner clear. `type` is one of `feat`, `fix`, `refactor`, `docs`, `test`, `chore`, `perf`, `build`, `ci`, `style`, `revert`. Prefer lowercase and hyphens. A pre-commit hook enforces this locally and in CI; CI skips this hook for PRs from forks.
- **PRs target `main`** — `main` is the unstable development branch. Work and PR off of `main`. Never push to `main` directly.
- **Don't force-push** unless after a rebase with conflicts
- **Minimize pushes** — every push triggers CI (~1 hour on self-hosted runners). Batch commits locally, push once.
- **Fill in the PR template** (`.github/pull_request_template.md`). CI's `PR description` job (`.github/scripts/check_pr_description.py`) fails when "Why do we need this?" or "What is this feature?" is empty, the CLA box is unchecked, "How to manually run this" mentions pytest, or the description has an em dash or more than 5,000 characters outside HTML comments.
- **No AI `Co-authored-by:` trailers in commits.** CI's `No AI co-authors` job fails the PR if any incoming commit has one (`packages/dimos-core/python/dimos/utils/commit_message.py`). The commit-msg hook that `pre-commit install` sets up removes them and "Generated with" signatures as you commit.

---

## Further Reading

- What to install (AppImage, checkout, `dimos-*` packages): `docs/installation/packages.md`
- Python package boundaries: `docs/development/packages.md`
- Module system: `packages/dimos-core/docs/usage/modules.md`
- Blueprints: `packages/dimos-core/docs/usage/blueprints.md`
- Visualization: `packages/dimos-visualization/docs/usage/visualization.md`
- Configuration: `packages/dimos-core/docs/usage/configuration.md`
- Testing: `docs/development/testing.md`
- CLI / dimos run: `packages/dimos-core/docs/usage/cli.md`
- Web (cockpit, web SDK, relay): `packages/dimos-web/docs/web/index.md`
- Datasets: `docs/development/large_file_management.md`
- Agent system: `packages/dimos-agents/docs/capabilities/agents/`
