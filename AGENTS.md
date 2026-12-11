# Dimensional AGENTS.md

## What is dimOS

dimOS composes robot stacks from modules. Modules exchange typed messages over streams, blueprints wire modules together, and skills expose methods such as `move_to()` and `follow_object()` to an agent.

## Before changing code

- Read the [code-quality rules](docs/coding-agents/code-quality-rules.md) for patterns that recur in review. The [coding-agent index](docs/coding-agents/index.md) covers style, tests, worktrees and docs. For Python tests, see the [unit-test skill](.agents/skills/python-unit-tests/SKILL.md).
- Follow [CONTRIBUTING.md](CONTRIBUTING.md) and [AI_POLICY.md](AI_POLICY.md). For outside contributions, the person submitting the change must understand and stand behind it. Small, safe fixes can go straight to a PR. Map non-trivial contributions to an accepted issue and start core architecture proposals in a discussion.
- For changes that can move hardware, test in simulation or replay before hardware. Report the robot, firmware and observations in the PR, or say that hardware was untested.
- Before pushing, run the checks under [Testing](#testing) and [Pre-commit & Code Style](#pre-commit--code-style). [Git Workflow](#git-workflow) covers the branch name, PR description and commit message checks that CI enforces.

## Quick Start

From the checkout root, preview the development installer before choosing how to run it.

```bash
bash scripts/install.sh --mode dev --project-dir . --dry-run
```

In a terminal, omit `--dry-run` to run interactively. Without a controlling terminal, use `--non-interactive` to accept defaults. These can include system packages, Linux sysctl and memlock changes, and a replay smoke test. Use `--no-sysctl` to skip system configuration and `--skip-tests` to skip the replay test. See [installation](docs/installation/index.md) for platform requirements. With system prerequisites and uv already installed, `uv sync --group tests --group lint` provisions the Python development tools. Activate the checkout environment with `source .venv/bin/activate`.

```bash
dimos list                       # discover available stacks; built-in demos are hidden
dimos run unitree-go2 --help      # inspect this stack's settings without starting it
```

Choose the run that matches your setup. For Go2 replay, the first run may download recorded sensor data.

```bash
dimos --replay run unitree-go2
```

On a real Go2, read the [Go2 platform guide](docs/platforms/quadruped/go2/index.md) first, then drop `--replay` and pass the robot's address with `--robot-ip`.

For G1 simulation, run the MuJoCo stack.

```bash
dimos --simulation run unitree-g1   # G1 in MuJoCo sim (GR00T whole-body control)
```

On G1 hardware, run the onboard stack.

```bash
dimos run unitree-g1                # real G1 hardware (on the G1, needs unitree-dds extra)
```

For an arm without hardware, `dimos run xarm7-planner-coordinator --choice arm=mock` uses the mock connection. The same blueprint supports a real xArm7 and MuJoCo. See the [first replay](docs/quickstart.md#run-your-first-replay) and the [custom arm guide](docs/capabilities/manipulation/adding_a_custom_arm.md).

## Tools available to you (MCP)

With an MCP-enabled stack running, inspect its modules and tools before calling a skill. For example, the Go2 Python agent stack can run with `dimos --replay run unitree-go2-agentic --daemon`.

```bash
dimos mcp status
dimos mcp modules
dimos mcp list-tools
dimos mcp call server_status
```

For a tool with parameters, use repeated `--arg key=value` or pass one JSON object with `--json-args`. On a stack with the Python agent listening, `dimos agent-send "say hello"` publishes a message through MCP. For the Node gateway, use the [on-robot agent guide](docs/usage/agent.md). Its `dimos agent load` command can add a missing MCP server to a running system. The following address assumes the default local configuration.

The MCP server runs at `http://localhost:9990/mcp` (`McpServerConfig.port`).

To connect a coding agent (Claude Code, Codex, Cursor, …) to it, see [dimos/agents/mcp/README.md](dimos/agents/mcp/README.md).

### Adding McpServer to a blueprint

To expose a module's skills, compose it with `McpServer`. This example defines a calculator server.

```python
from dimos.agents.mcp.mcp_server import McpServer
from dimos.agents.skills.demo_calculator_skill import DemoCalculatorSkill
from dimos.core.coordination.blueprints import autoconnect

calculator_server = autoconnect(DemoCalculatorSkill.blueprint(), McpServer.blueprint())
```

Add `Agent.blueprint()` when the stack also needs the Python LLM agent. See the [Go2 composition](dimos/robot/unitree/go2/blueprints/agentic/unitree_go2_agentic.py). The [typesafe Go2 stack](dimos/robot/unitree/go2/blueprints/agentic/unitree_go2_typesafe.py) uses a different agent.

## Repo Structure

| Location | Contents |
|---|---|
| `dimos/core/`, `dimos/spec/`, `dimos/msgs/` | Module lifecycle, streams, transports, blueprints, RPC contracts and message types |
| `dimos/robot/`, `dimos/cli/` | Robot implementations and built-in blueprints, CLI commands |
| `dimos/agents/` | Python agent, MCP and skills, and the TypeScript agent harness |
| `dimos/codebase_checks/` | Repository conventions checked by pytest |
| `web/`, `native/` | Deno relay, SDK and cockpit, native modules and language bindings |

## Architecture

### Modules

Autonomous subsystems. Communicate via `In[T]`/`Out[T]` typed streams. Run in forkserver worker processes.

```python
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.msgs.std_msgs.Int32 import Int32


class Doubler(Module):
    number: In[Int32]
    doubled: Out[Int32]

    async def handle_number(self, msg: Int32) -> None:
        self.doubled.publish(Int32(data=2 * msg.data))


doubler = autoconnect(Doubler.blueprint())

if __name__ == "__main__":
    ModuleCoordinator.build(doubler).loop()
```

The base module binds `async def handle_<input>` at startup and disposes the subscription on stop. While the handler is busy, only the latest pending input is kept. For a synchronous callback, `In.subscribe()` returns an unsubscribe function. Wrap it in `reactivex.disposable.Disposable` and pass it to `self.register_disposable(...)`. When overriding `start()` or `stop()`, keep `@rpc` and call the base method. See [module lifecycle and handlers](docs/usage/modules.md).

### Blueprints

`autoconnect()` returns a `MetaBlueprint`. Streams match by name and type. Use `.solidify()` to resolve choices into a `Blueprint`, or pass repeatable `--choice NAME=OPTION` flags to `dimos run`. In a Python script, guard the build and loop as above because forkserver workers import the script. Keep blueprint imports free of downloads, device connections and model loading.

For a built-in blueprint, expose a public module-level blueprint and run `uv run pytest dimos/robot/test_all_blueprints_generation.py`. This regenerates `dimos/robot/all_blueprints.py`. A local run that changes the file reports a test failure so you can inspect and include the generated diff. Prefix private helper blueprints with an underscore. External packages use installed Python entry points in the `dimos.blueprints` group.

### GlobalConfig

For `dimos run`, settings resolve from schema defaults through blueprint values, JSON config, `.env`, environment and CLI flags, in that order. Global environment names are uppercase field names. Transport also accepts `DIMOS_TRANSPORT`. Put device-specific settings on the module that owns them. Use `--module.field` after the blueprint name, or `MODULE__FIELD` in the environment. See [configuration](docs/usage/configuration.md).

### Transports

`ZenohTransport` is the default for typed messages with LCM encoding. `pZenohTransport` carries CBOR-encoded Python values. The legacy multicast alternatives are `LCMTransport` and `pLCMTransport`. `ROSTransport` bridges ROS topics. For DDS, `DDS_AVAILABLE` in [transport.py](dimos/core/transport.py) checks for `cyclonedds`. `DDSTransport` loads its DDS backend on construction. Install the optional dependency with `uv sync --extra dds --inexact`.

## CLI Reference

### Global flags

Every `GlobalConfig` field is a CLI flag: `--robot-ip`, `--simulation [mujoco|dimsim]` (bare `--simulation` means `mujoco`), `--replay/--no-replay`, `--viewer {rerun|none}`, `--n-workers`, etc. Flags override `.env` and env vars.

### Core commands

| Command | Description |
|---------|-------------|
| `dimos status` | Show the active run and its log path |
| `dimos shell` | Open IPython attached to the running modules' RPCs |
| `dimos log [-f] [-n N] [--json] [-r <run-id>]` | View per-run logs |
| `dimos stop` / `dimos restart` | Stop the stack or restart it with its original arguments |
| `dimos show-config` | Print the resolved global settings |
| `dimos graph <blueprint> [--rpc]` | Render stream wiring and optional RPC relationships to an SVG |
| `dimos spy` | Inspect topics, rates and sizes across transports |
| `dimos lcmspy / agentspy / humancli / top` | Debug/diagnostic tools |
| `dimos topic echo <topic> / send <topic> <expr>` | Topic pub/sub on the active transport |
| `dimos rerun-bridge` | Launch Rerun visualization standalone |

Log files use `logs/<run-id>/main.jsonl` in a checkout or the dimOS state directory's `logs/` in an installed package. The run registry uses `runs/<run-id>.json` under the state directory (normally `~/.local/state/dimos/`). See the [CLI reference](docs/usage/cli.md).

## Agent System

### Skills and RPC wiring

Declare a `Spec` protocol on the consumer and mark the provider methods with `@rpc`. The coordinator injects the provider. Use `.remappings()` to resolve ambiguity. A single structural match with differing type annotations can produce a warning and still be wired. See [RPC wiring](docs/usage/modules.md#triggering-side-effects-via-specs).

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
    _frame: FrameSpec

    @skill
    def report_frame(self) -> str:
        """Report the robot's base frame name."""
        return self._frame.frame_name()


frame_tools = autoconnect(BaseFrame.blueprint(), FrameSkills.blueprint())
```

`@skill` marks a method as both an RPC and an agent tool. Use it alone, without `@rpc`. Annotate each parameter and give it a concise docstring. Omitting the docstring raises `ValueError` during skill discovery. The tool schema uses the docstring for its description and parameter annotations for types. Return a descriptive string or an object with `agent_encode()`, such as `SkillResult`.

Include the skill module in the running blueprint. For skills that share a capability, declare it with `@skill(uses=["movement"])`. The default lifecycle is `"instant"`. A `"background"` skill that returns while work continues must use `start_tool` and `stop_tool` so its capabilities can be released.

When the agent needs usage guidance, update the prompt for [default Go2](dimos/agents/system_prompt.py), [manipulation](dimos/robot/manipulators/common/agent_prompts.py) or [drone](dimos/robot/drone/blueprints/agentic/drone_agentic.py).

## Testing

```bash
uv run pytest dimos/core/coordination/test_blueprints.py -v
uv run pytest
uv run --group lint mypy
uv run --group lint deptry dimos --config pyproject.toml
```

Default pytest excludes `self_hosted`, `self_hosted_large`, `web_browser` and `native_e2e`. `./bin/pytest-slow` builds native test prerequisites, fetches test data, and runs tests under `dimos/` with `-m 'not self_hosted_large'`. The [e2e workflow](.github/workflows/e2e.yml) runs daily and can be dispatched on a branch.

Place Python unit tests beside the code. Assert observable results, clean up resources in fixtures, and wait for asynchronous conditions with a timeout. Use normal constructors and patch the dependency a test needs to isolate. Prefix manual test scripts with `demo_`.

| Changed area | Local check |
|---|---|
| Web relay, SDK or cockpit | Run `deno lint` from `web/`, then `deno task check` and `deno task test` from the affected `web/`, `web/sdk/` or `web/cockpit/` workspace. See [web development](docs/web/development.md). |
| TypeScript agent | From `dimos/agents/`, install dependencies with `npm ci`, then run `npm run check` for type checking, tests and build. |
| Rust or message schemas | Run `cargo fmt --all -- --check` in the affected Rust workspace. For changes to `.lcm` schemas or the Rust message bindings, run `python3 bin/rust-messages-check` from the repository root. |

## Pre-commit & Code Style

Activate the venv before committing. If hooks have not been installed in this checkout, run `pre-commit install`. The configuration installs the pre-commit and commit-msg stages.

- For Python under `dimos/`, import from the defining module. Keep imports at the top except for cycles and justified heavy or optional dependencies. Import `cv2`, `open3d` and `rerun` inside the using function, or under `TYPE_CHECKING` for annotations. The eager-import check exempts `test_*.py` and `conftest.py`.
- Leave subpackages under `dimos/` without `__init__.py`. The root `dimos/__init__.py` is allowed. Omit `__all__` and bare `_ = ...` assignments. Tuple unpacking can use `_`.
- Use `setup_logger()` from `dimos.utils.logging_config`. The [codebase checks](dimos/codebase_checks/) also flag section-banner comments, missing RPC decorators on overrides and use of `__new__` to bypass test construction.
- Use type annotations and strict mypy. Use `requests` for HTTP and `Any` for JSON values. Put ports and URLs on the owning configuration. In `docs/`, spell the project name `dimOS` and avoid em dashes.

## Git Workflow

Create a branch named `<who>/<type>/<topic>`, target `main`, and prefer lowercase and hyphens. See the [allowed branch types](bin/hooks/branch_name_check). Never push to `main` directly. Run pytest and pre-commit locally before pushing, and batch commits: every push to an open PR starts a full CI run. Do not force-push or spam pushes ([CONTRIBUTING.md](CONTRIBUTING.md)).

Use the [PR template](.github/pull_request_template.md). Fill in both "Why do we need this?" and "What is this feature?". Keep the description within 5,000 characters excluding HTML comments, and avoid em dashes. The optional manual-run section is for reviewer steps and expected results. The validator rejects the word `pytest` there. CI requires the CLA box to record the contributor's acknowledgment.

CI rejects recognized AI `Co-authored-by:` trailers in incoming commits. The local commit-msg hook also filters recognized "Generated with" signatures. See the [commit message check](dimos/utils/commit_message.py).

## Further Reading

- Module system: `docs/usage/modules.md`
- Blueprints: `docs/usage/blueprints.md`
- Visualization: `docs/usage/visualization.md`
- Configuration: `docs/usage/configuration.md`
- Testing: `docs/development/testing.md`
- CLI / dimos run: `docs/usage/cli.md`
- Web (cockpit, web SDK, relay): `docs/web/index.md`
- LFS data: `docs/development/large_file_management.md`
- Agent system: `docs/capabilities/agents/`
