# Agentic xArm Simulation

`xarm-grasp-agent` runs the xArm grasping stack (perception, planning and
control), an MCP server and the built-in agent together. It runs on a real xArm
by default; this guide runs it in MuJoCo with `--simulation mujoco` to walk
through dimos's agentic manipulation stack.

The agent's skills find objects and tell the planner about surfaces. It has no
skills that move the arm or the gripper: drive those through the
[Python API](/docs/capabilities/manipulation/python_api.md).

See the [manipulation capability overview](/docs/capabilities/manipulation/index.md) for
the underlying planning and perception stack.

## Prerequisites

Use the [official installer](/docs/installation/index.md) first; its default extras include manipulation. To add the dependencies to an existing developer environment:

```bash
uv sync --extra manipulation --inexact
```

This installs perception, EdgeTAM, MuJoCo, web/MCP, and agent dependencies
together. The built-in agent requires an `OPENAI_API_KEY`; EdgeTAM requires a
CUDA or MPS device. Robot assets and model weights are downloaded separately.


## Start and stop

Run in the foreground:

```bash
uv run dimos run xarm-grasp-agent --simulation mujoco
```

Or run it as a daemon:

```bash
uv run dimos run xarm-grasp-agent --simulation mujoco --daemon
```

Inspect and control the run from another terminal:

```bash
uv run dimos status
uv run dimos log
uv run dimos stop
```

Use `dimos log -f` to follow the log while the run is active.

## Daily interaction

For normal interactive use, start the human-friendly terminal client:

```bash
uv run dimos humancli
```

It connects to the running agent so you can send prompts and read responses in
one session.

### Try these prompts

localize confirms an object only once the camera has seen it from two arm
poses. Move the arm to a second pose first, from `uv run dimos shell`:

```python skip
from dimos.manipulation.sdk import Arm
Arm.from_app(app).move_linear(dy=0.08)
```

Then find the objects on the table:

```text
Scan for objects.
```

## Debugging and testing interfaces

Use `agent-send` for one-shot input through the MCP server when testing or diagnosing the agent:

```bash
uv run dimos agent-send "Report the visible objects."
```

The blueprint also includes an MCP server. Use these commands for direct
server inspection and tool-level testing:

```bash
uv run dimos mcp status
uv run dimos mcp list-tools
```

For example:

```bash
# localize confirms an object from two camera poses, so move the arm first (see above)
uv run dimos mcp call localize --json-args '{"objects": "gray can", "start": -30, "duration": 30}'
```
