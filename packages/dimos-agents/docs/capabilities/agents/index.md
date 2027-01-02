# Agents and MCP

<a id="agents"></a>

Use `McpServer` to expose `@skill` methods on dimOS modules as Model Context Protocol (MCP) tools, with or without the built-in `Agent`.

To try the Python `Agent` in a blueprint, [run the Go2 simulation](/docs/quickstart.md#llm-agent). The separate [`dimos agent` CLI](/packages/dimos-agents/docs/usage/agent.md) requires a source checkout and Node.js.
To integrate with a running system, see the [Python agent runtime](/packages/dimos-agents/docs/usage/agent/runtime.md) and
[client SDK](/packages/dimos-agents/docs/usage/agent/sdk.md).

## Architecture

The built-in agent runs as a dimOS module. It calls tools to request a camera frame, query spatial memory or give a navigation goal. The robot's controllers handle motion.

For example, the [`observe()` skill](/packages/dimos-agents/docs/capabilities/agents/vision.md) reads one frame from the camera stream when called. The model gets an image, not the continuous feed. The default [Zenoh transport](/packages/dimos-core/docs/usage/transports/index.md#choosing-a-backend) does not require ROS 2.

<details>
<summary>Pikchr</summary>

```pikchr fold output=assets/agent_architecture.svg
color = white
fill = none
boxrad = 5px

Input: box "humancli / cockpit chat" "dimos agent-send" fit wid 170% ht 170%
arrow right 0.85in "human_input" above "In[str]" below
Agent: box "Agent" "LangGraph + LLM" fit wid 170% ht 170%
Skills: box "@skill methods" "on any Module" fit wid 170% ht 170% \
    with .w at (Agent.e.x + 0.9in, Agent.e.y)
arrow right 0.5in from Skills.e
Robot: box "Robot" fit wid 200% ht 190%

# The agent calls a skill and waits for what it returns, so the two directions
# get their own lane rather than one arrow standing in for both.
arrow from (Agent.e.x, Agent.e.y + 0.13in) to (Skills.w.x, Skills.w.y + 0.13in) \
    "skill call (RPC)" above
arrow from (Skills.w.x, Skills.w.y - 0.13in) to (Agent.e.x, Agent.e.y - 0.13in) \
    "result" below

arrow from Agent.n up 0.5in then left until even with Input.n then to Input.n \
    "agent: Out[BaseMessage]" above
```

</details>

![output](assets/agent_architecture.svg)

**Agent** (`dimos/agents/agent.py`) is a `BaseAgent`, the `Module` in `dimos/agents/base_agent.py` that declares its streams:
- `human_input: In[str]`: receives text from `humancli`, the cockpit chat, or `agent-send`
- `agent: Out[BaseMessage]`: publishes the transcript: human input, agent responses (text, tool calls), tool results, and the turns fed to the model on a tool's behalf (`[tool:<name>]` stream updates, image artefacts tagged with the tool name in `additional_kwargs`), which chat UIs render as tool output
- `agent_idle: Out[bool]`: signals when the agent is waiting for input

The agent uses LangGraph with a configurable LLM. The default is `gpt-5.6-luna` and you need to provide an `OPENAI_API_KEY` environment variable. On startup, `McpServer` discovers `@skill` methods on deployed modules via RPC. `Agent` fetches the tools from the server over MCP and exposes them to the LLM as LangChain tools. A blueprint with no `McpServer` and no `mcp_server_url` gives the agent no tools.

When an MCP skill reports failure, its LangChain tool message has status `error`. A failed continuation sends the diagnostic to the agent’s message queue.

### Input and output types

Every agent subclasses `BaseAgent[Input, Output]` and answers `infer(x: Input) -> Output`, which is also an RPC. The types are kept on the class:

```python skip
from dimos.agents.agent import Agent

Agent.input_type, Agent.output_type            # (HumanMessage, AIMessage)
Agent.accepts(HumanMessage("walk to the door"))  # True
app.get_module("Agent").infer(HumanMessage("what do you see?")).text
```

`infer` runs one turn and returns its answer. It shares its history with messages that arrive on the input stream. A background skill the turn starts keeps running after `infer` returns.

An input with several parts is one dataclass:

```python skip
@dataclass(frozen=True)
class RobotQuery:
    state: JointState
    odom: Odometry
    command: str

class RobotAgent(BaseAgent[RobotQuery, str]):
    @rpc
    def infer(self, x: RobotQuery) -> str: ...
```

A subclass that names no types raises `TypeError` when it is defined.

## Skills

To expose a Python method as an MCP tool, decorate it with `@skill` and include its `Module` alongside `McpServer` in your blueprint.

```python
from dimos.agents.annotation import skill
from dimos.core.module import Module

class MySkillContainer(Module):
    @skill
    def wave_hello(self) -> str:
        """Wave at the nearest person."""
        # ... robot control logic ...
        return "Waving!"
```

**Rules:**
- Parameters must be JSON-serializable primitives (`str`, `int`, `float`, `bool`, `list`, `dict`).
- Docstrings become the tool description the LLM sees. Write them clearly so the agent has sufficient context.
- The function should return a `str`, or any object implementing `agent_encode()` (such as an `Image` or a `SkillResult`, `dimos/agents/skill_result.py`); other return values are converted with `str()`. The result is what the agent uses to decide what to do next.

### Built-in Skills

| Skill | Module | Description |
|-------|--------|-------------|
| `move_to(x, y, degrees, relative)` | `UnitreeSkillContainer` | Drive to a world position; `relative=True` for a forward/left offset from where it stands |
| `execute_sport_command(command_name)` | `UnitreeSkillContainer` | Unitree sport commands (sit, stand, flip, etc.) |
| `wait(seconds)` | `UnitreeSkillContainer` | Pause execution |
| `observe()` | `ObserveSkill` | Capture and return current camera frame |
| `navigate_with_text(query)` | `NavigationSkillContainer` | Navigate to a location by description. Returns at once; a tool update reports when the robot stops |
| `tag_location(location_name)` | `NavigationSkillContainer` | Tag current position for later recall |
| `stop_navigation()` | `NavigationSkillContainer` | Cancel current navigation goal |
| `follow_person(query)` | `PersonFollowSkillContainer` | Visual servoing to follow a described person |
| `stop_following()` | `PersonFollowSkillContainer` | Stop person following |
| `speak(text)` | `SpeakSkill` | Text-to-speech through robot speakers |
| `where_am_i()` | `GoogleMapsSkillContainer` | Current street/area from GPS |
| `get_gps_position_for_queries(queries)` | `GoogleMapsSkillContainer` | Look up GPS coordinates |
| `set_gps_travel_points(points)` | `GpsNavSkillContainer` | Navigate via GPS waypoints |
| `map_query(query_sentence)` | `OsmSkill` | Search OpenStreetMap with VLM |

## MCP

External clients and the built-in agent can share one MCP server.

On `main`, open both terminals in the same directory for the demo below. This keeps them in the same default [domain](/packages/dimos-core/docs/usage/transports/index.md). After the demo starts, run `dimos status` there and use the reported MCP URL if it differs from the default. In dimOS 0.0.16.post1, `dimos status` does not show the URL.

* `McpServer` exposes methods annotated with `@skill` as MCP tools over Streamable HTTP at `http://localhost:9990/mcp` by default. External MCP clients can connect directly without running `Agent`.
* `Agent` has a LangGraph LLM which calls MCP tools from `McpServer`.

The [v0.0.16 example](https://github.com/dimensionalOS/dimos/blob/e9e0cb717b820bebd68e180f5a85ebb9f0dc3fd4/dimos/core/demos/stress_test_blueprint.py#L20-L27) pairs `StressTestModule` with `McpServer`. It uses no robot hardware or LLM. Its [integration test](https://github.com/dimensionalOS/dimos/blob/e9e0cb717b820bebd68e180f5a85ebb9f0dc3fd4/dimos/core/test_mcp_integration.py#L149-L153) calls `ping` and checks that it returns `"pong"`.

It needs `dimos-agents`. No API key is needed. `dimos list` hides demos, so run this one by name:

```bash
dimos run demo-mcp-stress-test
```

In a second terminal in the same environment, check that `ping` and `echo` appear in the tool list:

```bash
dimos mcp list-tools                                # List available skills
dimos mcp call ping                                 # Prints pong
dimos mcp call echo --arg message=hello             # Prints hello
dimos mcp status                                    # Server status
```

With only the demo running, call the same [`echo(self, message: str)`](/packages/dimos-core/python/dimos/core/demos/stress_test_module.py#L33) skill from Python:

```python skip
from dimos.agents.mcp.mcp_adapter import McpAdapter

client = McpAdapter.from_run_entry()
print(client.call_tool_text("echo", {"message": "hello"}))
```

This prints `hello`. To expose your own `@skill` methods, replace `StressTestModule.blueprint()` in the [example blueprint](/packages/dimos-core/docs/usage/cli.md#dimos-mcp) with your module's blueprint. You can [build it in Python](/packages/dimos-core/docs/usage/blueprints.md#building) or [register it for `dimos run`](/packages/dimos-core/docs/usage/blueprints.md#publishing-external-blueprints).

Connect an external coding agent (Claude Code, Codex, Cursor, and more):

```bash
npx add-mcp http://localhost:9990/mcp --name dimos
npx add-mcp list
```

Stop the demo with Ctrl+C before switching blueprints. To expose Go2 skills on recorded data without the built-in agent, start `dimos --replay run unitree-go2-agentic --disable agent --disable speak-skill`.

`dimos run mcp-server` alone exposes the server's own tools but no Go2 skills. Even if `agent_send` is listed, it only publishes a message; it does not start an agent. See the [MCP server README](/packages/dimos-agents/python/dimos/agents/mcp/README.md) for global setup and MCP Inspector.

## Input Methods

| Method | How it works |
|--------|-------------|
| `humancli` | Standalone terminal: type messages, see responses |
| `dimos agent-send "text"` | One-shot CLI command via MCP (needs `McpServer`) |
| Cockpit chat | Browser chat panel with push-to-talk (Whisper STT). See the [cockpit](/packages/dimos-web/docs/web/cockpit.md#chat) |

## Models

| Config | Model | Notes |
|--------|-------|-------|
| Default | `gpt-5.6-luna` | Requires `OPENAI_API_KEY` |
| `ollama:llama3.1` | Local Ollama | Requires `ollama serve` running |
| Custom | Any LangChain-compatible | Set via `Agent.blueprint(model="...")` |

## M20 graph agent

`dimos --robot-ip <ip> run m20-graph-agent` starts the vendor M20 stack with a live retrieval index. Graph adapters decode the front camera, project `slam_body_points` to sparse depth, and keep a `retrieval_index.v1` bank. Chat reaches the agent through MCP or `dimos agent-send`.

Object names need OneFormer (`torch` and `transformers`). A checkout `uv sync` already installs those through the workspace test group. An installed package needs `uv sync --package dimos-agents --extra graph --inexact`. Captions need `OPENAI_API_KEY`. The graph run uses the vendor M20 mode; sim and rust modes do not publish the camera and body-cloud streams the graph reads.

## Videos-only memory

[`video-only-memory-agent`, `video-memory-from-recording`, and `m20-video-memory-agent`](/packages/dimos-agents/docs/capabilities/agents/video-memory.md) build a searchable memory from `color_image` only. The recording blueprint needs `--videorecordingsource.frames-dir` or `--videorecordingsource.video-path`.
