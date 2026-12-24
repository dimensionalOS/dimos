# CLI Reference

The `dimos` CLI manages the full lifecycle of a dimOS robot stack: start, stop, inspect, and interact.

## Global Options

Every [`GlobalConfig`](/packages/dimos-core/docs/usage/configuration.md) field is available as a CLI flag. Flags override environment variables, `.env`, and blueprint defaults.

```bash
dimos [GLOBAL OPTIONS] COMMAND [ARGS]
```

| Flag | Type | Default | Description |
|------|------|---------|-------------|
| `--robot-ip` | TEXT | `None` | Robot IP address |
| `--robot-ips` | TEXT | `None` | Multiple robot IPs |
| `--simulation` | TEXT | empty | Select simulation (`mujoco` or `dimsim`); a bare flag selects MuJoCo. `dimsim` needs a source checkout |
| `--replay` / `--no-replay` | bool | `False` | Use recorded replay data |
| `--replay-db` | TEXT | `8a19846a0adf5755815fd039492c0255/go2_short` | Recording to replay: a [reference](/docs/development/large_file_management.md), or a `.db` or `.mcap` path |
| `--record [sqlite\|mcap]` | `sqlite\|mcap` | off | Record selected streams to one artifact; bare `--record` means SQLite, and `mcap` records with the experimental Rust engine ([Recording](/packages/dimos-core/docs/usage/recording.md)) |
| `--record-topics` | TEXT | `*` | Comma-separated globs on stream names to record |
| `--viewer` | `rerun\|none` | `rerun` | Visualization backend |
| `--n-workers` | INT | `2` | Number of forkserver workers |
| `--transport` | `lcm\|zenoh` | `zenoh` | Transport backend for streams, RPC, and TF. Zenoh is the default on every platform and is pinned to localhost until you pass `--robot-ip` or enable scouting. Set `DIMOS_TRANSPORT` (env var or `.env`) to switch every process at once. Standalone CLIs like `humancli`, `agentspy`, and `dtop` also accept `--transport`. |
| `--dtop` / `--no-dtop` | bool | `False` | Publish live resource stats for `dtop` |
| `--robot-model` | TEXT | `None` | Robot model identifier |
| `--robot-width` | FLOAT | `0.3` | Robot width in meters, shared by the navigation and patrol modules |
| `--robot-rotation-diameter` | FLOAT | `0.6` | Robot rotation diameter in meters |

### Configuration Precedence

Values resolve in this order: schema defaults → blueprint values → JSON config → `.env` → environment → CLI flags. Global environment variables use uppercase field names, such as `ROBOT_IPS` (transport also accepts `DIMOS_TRANSPORT`).

`dimos` reads two `.env` files: the one of the checkout it runs from, then the one in the working directory. An installed package has no checkout, so put its `.env` in the folder you start `dimos` from. A variable that is already set is kept, so the environment wins over both files and the checkout's file wins over the working directory's.

Module settings go after the blueprint names, for example `dimos --replay run unitree-go2 --go2connection.replay-exit true`. Use `dimos run <blueprint> --help` for that stack's options. See [Configuration](/packages/dimos-core/docs/usage/configuration.md#migrating-former-global-settings) for the migration from global flags.

Module booleans require an explicit value (`--go2connection.replay-exit true` or `--go2connection.replay-exit=true`); they have no bare-flag or `--no-` form. Global booleans still accept paired flags such as `--replay` / `--no-replay`.

Replays log their source, duration (in recorded seconds), speed and loop setting at startup, then report when all recorded streams finish. The stack stays running for inspection unless replay exit is enabled. To keep Go2 replay data flowing during longer checks, run `dimos --replay run unitree-go2 --go2connection.replay-loop true`.

---

## Commands

### `dimos imitation`

| Command | Purpose |
| --- | --- |
| `dimos imitation control` | Attach one panel for available episode and policy controls |
| `dimos imitation prepare RECORDING_DIR --output DATASET_DIR` | Convert saved episodes to a new LeRobot dataset directory |
| `dimos imitation inspect ARTIFACT [--verbose] [--json]` | Inspect a recording or prepared dataset |
| `dimos imitation visualize DATASET_DIR --episode 0` | View a local LeRobot episode in Rerun |
| `dimos imitation train [LEROBOT_ARGS...]` | Forward arguments to isolated `lerobot-train`, including `--help` |

The panel discovers episode and rollout controls in a stack launched with
`dimos run`. Q detaches. **Stop stack…** requests shutdown after confirmation;
an active episode must first be saved or discarded. `dimos stop` also shuts down
the runtime.

See [Imitation learning](/packages/dimos-imitation/docs/capabilities/manipulation/imitation-learning.md)
for tutorials, task guides, and compatibility limits.

### `dimos run`

Start one or more robot blueprints. Built-in dimOS blueprints use bare names such as
`unitree-go2`; external blueprints installed from Python packages use namespaced names
such as `my-robot-stack.go2`.

```bash
dimos run <blueprint> [<blueprint> ...] [--daemon] [--disable <module>]... [--choice NAME=OPTION]... [--<config-field> <value> ...]
```

| Option | Description |
|--------|-------------|
| `--config`, `-c` | Path to a JSON configuration file; dynamic flags override its values |
| `--daemon`, `-d` | Run in background (double-fork, health check, writes run registry) |
| `--disable` | A module to exclude, by its registry name such as `speak-skill`; repeat the flag for each module |
| `--choice` | Select a named blueprint alternative with `NAME=OPTION`; repeat for multiple choices. Choices without defaults are required. See [Choices](/packages/dimos-core/docs/usage/blueprints.md#choices). |
| `--<config-field>` | Set a blueprint configuration field using its kebab-case name, for example `--voxel-size=1`; qualify ambiguous fields as `--pgovoxelmapper.voxel-size=1` |
| `--local-relay` | Start a relay on this machine and open the cockpit in the browser (see [Web](/packages/dimos-web/docs/web/index.md)) |
| `--relay-url` | Connect the robot to a relay started elsewhere, by its HTTP URL. `--relay-ca` adds a private CA and `--relay-key` the robot's key (see [Bridge](/packages/dimos-web/docs/web/bridge.md#robot-side-options)) |
| `--help` | Display the run options and available blueprint configuration flags |

Dynamic values accept both `--field=value` and `--field value`. A shorthand is
available only when it identifies one active module. If two modules expose the
same field, the CLI reports the ambiguity and lists stable qualified forms such
as `--pgovoxelmapper.map-file`. Global flags work on either side of
`run`; older wrapper-style overrides are no longer accepted.

```bash
# Foreground replay without a robot (Ctrl-C to stop)
dimos --replay run unitree-go2

# Background replay
dimos --replay run unitree-go2-agentic --daemon

# Replay with Rerun viewer
dimos --replay --viewer rerun run unitree-go2

# Record every stream of a run, then replay it. recordings/ is under a Git checkout;
# an installed package writes to ~/.local/state/dimos/recordings/<run-id>/memory.db
dimos --record --simulation run unitree-go2
dimos --replay --replay-db recordings/<run-id>/memory.db run unitree-go2

# Replay Big Office (Zenoh is the default transport)
dimos --transport=zenoh --dtop --replay --replay-db=e66f5472e72f370446d8dcd802f70f3c/go2_bigoffice run unitree-go2

# Real robot
dimos run unitree-go2-agentic --robot-ip 192.168.123.161

# Set the map voxel size and exit at the end of replay (both value forms are accepted)
dimos --replay run unitree-go2 --pgovoxelmapper.voxel-size 0.1 --go2connection.replay-exit=true

# Compose modules dynamically
dimos --replay run unitree-go2 keyboard-teleop

# Run an externally packaged blueprint
dimos run my-robot-stack.go2

# Compose built-in and external blueprints
dimos --replay run unitree-go2 my-robot-stack.keyboard-teleop

# Disable specific modules
dimos --replay run unitree-go2-agentic --disable agent --disable speak-skill
```

External blueprint names are always fully qualified as
`<canonical-distribution-namespace>.<external-local-blueprint-name>`. The namespace is
derived from the installed Python distribution name by lowercasing it and collapsing
runs of `-`, `_`, and `.` into `-`. The local blueprint name is the entry point name
and must be lowercase kebab-case, for example `keyboard-teleop`.

Heavy replay workloads can be unreliable over LCM UDP, which is one reason `zenoh` is the default transport; you can still force either path explicitly with `--transport=lcm` or `--transport=zenoh`.

When `--daemon` is used, the process:
1. Builds and starts all modules (foreground, so you see errors)
2. Runs a health check (polls worker PIDs)
3. Forks to background, writes a run registry entry
4. Prints the run ID, daemon PID, log path, and the MCP endpoint when the stack provides one.
5. Lets go of the terminal. From then on, what a process prints goes to its own file in the log folder of the run. See [`dimos log`](#dimos-log).

A run stops its modules before it exits. That holds for Ctrl-C, for SIGTERM (`dimos stop`) and for SIGHUP. A foreground run gets SIGHUP when its terminal goes away, for example when an SSH connection drops. For the rest of the stop it prints to the files of a daemon. Under `nohup` it keeps running.

If the main process is killed, each worker still stops its modules. A worker that gets SIGTERM does the same. The watchdog gives workers up to 50 s to finish cleanup after the main process dies. This allows a motor command already in progress to finish before power-off.

#### Adding a New Blueprint

For an in-repository dimOS blueprint, define a module-level `Blueprint` or
`MetaBlueprint` variable in a file below a `blueprints/` folder, its
[role folder](/docs/development/packages.md#role-folders), and regenerate the built-in
registry:

```bash
pytest packages/app/python/dimos/robot/test_all_blueprints_generation.py
```

This regenerates `dimos/registry/<package>.py`, the list of the
[package](/docs/development/packages.md) that owns the blueprint's file.
`dimos.robot.all_blueprints` merges the lists of all packages. External
packages do not edit those files. They expose blueprints through Python package entry
points. See [blueprints](/packages/dimos-core/docs/usage/blueprints.md) for composition and external
publishing details.

### `dimos graph`

Render a Blueprint's stream flow as a Graphviz SVG without starting the Blueprint or
opening its runtime transports. RPC relationships are hidden by default; pass `--rpc`
to include RPC contracts and their declared Spec methods as dashed edges.

```bash
dimos graph unitree-go2-agentic
dimos graph unitree-go2-agentic --rpc --output go2-agentic.svg
```

The default output is `<blueprint>.svg` in the current directory. Graphviz's `dot`
executable must be installed.

### `dimos shell`

Open an IPython session attached to the coordinator on the configured transport bus:

```bash skip
dimos shell
```

The command requires an interactive terminal. For scripts and automation, use
`Dimos.connect()` through the [Python API](/packages/dimos-core/docs/usage/python-api.md) instead.
While attaching, the shell displays a waiting indicator and retries coordinator
discovery within the default five-second connection budget.

The shell starts with five names:

| Name | Purpose |
|------|---------|
| `app` | Connected `Dimos` instance; access modules and invoke RPCs directly |
| `guide()` | Reprint the shell's quick-start guide |
| `modules()` | Print module instances, classes, and RPC counts |
| `rpcs()` | Print every RPC's signature and docstring summary |
| `describe(value)` | Pretty-print a module or RPC's signature and documentation |

For example:

```python skip
modules()
guide()
rpcs("StressTestModule")
describe("StressTestModule.ping")
app.StressTestModule.ping()
```

For example, `describe("StressTestModule.echo")` prints:

```text
RPC: StressTestModule.echo
Signature: echo(message: str) -> str

Documentation:
Echo a message back to the caller.
```

Use `app.describe(...)` when you want the structured `ModuleInfo` or `RpcInfo`
record instead of formatted output.

A deployed module can add a name of its own. It gives the dotted path of a helper class
in its `shell_helper` attribute, and the shell binds the helper and says so in its banner.
The calibration module adds `cal` this way. See
[arm calibration](/packages/dimos-manipulation/docs/capabilities/manipulation/arm_calibration.md).

Discovery is live, so modules loaded after attachment appear on the next
`modules()` or `rpcs()` call. Use `app.list_modules()` and `app.list_rpcs()` when
you want structured records. Exact instance names select one deployment when
multiple instances share a class.

RPC calls execute immediately against the running system. The shell does not filter
methods or ask for confirmation, so an RPC may move hardware or change lifecycle
state. Start with a non-hardware, simulation, or replay stack.

Exiting IPython closes only the shell's client connection. The coordinator and its
modules keep running. If the coordinator stops or restarts, calls fail visibly; start
a new `dimos shell` session to reconnect.

The shell normally displays the CLI run ID and blueprint. Coordinators launched
directly from Python have no run-registry metadata and are shown as
`unregistered coordinator`.

### `dimos status`

Show the running dimOS instance for the active domain, or all running instances.

```bash
dimos status [--all]
```

| Option | Description |
|--------|-------------|
| `--all`, `-a` | Show all running dimOS instances across all domains |

Reads the run registry, verifies that each PID is alive and still belongs to the run, and displays the run ID, PID, domain, blueprint name, uptime, and log path. If a stack provides an MCP server, its full endpoint URL is also shown. It also lists each Rust recorder of a run as `recording`, `finishing`, `finished` or `dead`, with its PID and file.

A worker process that exited without being asked to is listed as `Dead:`, with its PID, the signal or exit code, and its modules. `dimos status` then exits with status 1:

```
  Dead:      worker 1 (PID 733015), SIGSEGV, 0m 12s ago, modules: Faulty
```

`main.jsonl` has the same exit as a `Worker died` record. A worker that was replaced, for example by a restart of its module, is no longer listed. The list comes from `state.json` in the log folder of the run, so it does not need a coordinator that answers.

The modules are listed by the name they were deployed under: the instance name, or the class name of a module without one.

For a hosted run, each fragment writes `state-<host id>.json` to the log folder of its Host. `dimos status` reads the files in the log folder of the machine it runs on, and says so in a `Workers:` line. It does not see a worker that died on another machine.

### `dimos stop`

Stop the running dimOS instance.

```bash
dimos stop [--force]
```

| Option | Description |
|--------|-------------|
| `--force`, `-f` | Immediate SIGKILL (skip graceful SIGTERM) |

By default, `dimos stop` sends SIGTERM and waits up to 70 s before SIGKILL. Workers have 10 s to acknowledge shutdown and then up to 50 s for cleanup. The remaining time covers escalation and coordinator cleanup. The command removes the run registry entry.

If an older entry has no process identity, `dimos stop` and `dimos restart` leave the process and entry alone. A PID and a wall-clock timestamp cannot identify the original process after a reboot.

A registry entry can outlive its run, for example after a power cut, and its PID can then belong to another process. `dimos stop` sends no signal to a process that it cannot verify to be the run. It prints why and exits with status 1. `dimos restart` does the same.

If the run has Rust recorders, `dimos stop` then waits for each to finish its file, with no time limit, and prints the file. With `--force` it kills them, which leaves their files unfinished.

### `dimos record`

Record a running dimOS instance with the Rust engine, and stop recording it. See [Recording](/packages/dimos-core/docs/usage/recording.md#recording-a-running-instance).

```bash
dimos record start [--run <run-id>] [--topics <globs>]
dimos record stop [--run <run-id>]
```

| Option | Description |
|--------|-------------|
| `--run`, `-r` | Run ID. Default: the running instance of the active domain |
| `--topics` | Comma-separated globs on stream names to record. Default `*` |

`start` returns once the recorder is subscribed and prints its file, `recordings/<run-id>/memory-<HHMMSS>.mcap`. `stop` finishes every recording of the instance and waits for the files. The instance keeps running.

### `dimos restart`

Restart the running instance with the same original arguments.

```bash
dimos restart [--force]
```

| Option | Description |
|--------|-------------|
| `--force`, `-f` | Force kill before restarting |

Reads saved CLI args from the run registry, stops the current instance, then re-runs with the same arguments.

The new instance runs on the Python that runs `dimos restart`, not on the stored program path. So a restart also works after dimOS was installed again in another folder: run `restart` from the new install.

Restart reloads unchanged `.env` values from the saved directory and keeps shell overrides and CLI flags passed to `dimos run` (for example, `dimos --n-workers 5 run ...`). dimOS omits only credential flags it recognizes, such as `--relay-key`, from the run file. **Do not pass credentials through other module options.** dimOS saves those options exactly as typed, including passwords passed with `--spothighlevel.password`. Inside `dimos shell`, setting a variable to its inherited value looks unchanged. Before restarting from IPython, return to the attached workspace (if you used `%cd`) and pass its domain, for example `!_DIMOS_DOTENV_KEYS= N_WORKERS=5 dimos --domain-id demo restart` after `dimos --domain-id demo shell`. `dimos restart` prefers the most recent matching run in the current workspace. If there is no local match, it can restart the most recent matching run in another workspace. `--domain-id` alone cannot distinguish worktrees that share a domain. Omit `--domain-id` only when the command resolves the intended domain in the intended workspace.

Clearing `_DIMOS_DOTENV_KEYS` treats **all** already inherited settings as exports for that one command, so edits to other already inherited `.env` keys will not reload (new keys still load) and `dimos agent` will not filter those inherited keys. Use it per command rather than exporting it globally.

### `dimos log`

View logs from a dimOS run.

```bash
dimos log [OPTIONS]
```

| Option | Description |
|--------|-------------|
| `--follow`, `-f` | Follow log output (like `tail -f`) |
| `--lines`, `-n` | Number of lines to show (default: 50) |
| `--all`, `-a` | Show full log |
| `--json` | Raw JSONL output (for piping to `jq`) |
| `--run`, `-r` | Specific run ID (defaults to most recent) |

```bash
dimos log                    # last 50 lines, human-readable
dimos log -f                 # follow in real time
dimos log -n 100             # last 100 lines
dimos log --json | jq .event # raw JSONL, extract events
dimos log -r 20260306-143022-a3f1-unitree-go2  # specific run
```

`dimos log` shows the live run in the selected domain. If there is no match, it searches the
log directory for stopped runs and failed starts across all domains and shows the one with
the latest start time. Use `--run` to select a specific run.

All processes (main + workers) write to the same `main.jsonl`. Filter by module:

```bash
dimos log --json | jq 'select(.logger | contains("RerunBridge"))'
```

`main.jsonl` holds only log records. What the processes of a daemon print is in the same folder,
in `stdio-coordinator.log` and one `stdio-worker-<id>.log` per worker. Look there for `print()`
output, Python warnings, uncaught exceptions of threads, and crash messages of native code. The
`Deployed module.` records of `main.jsonl` give the `worker_id` of each module. `dimos log` does
not show these files.

A small writer process reads each worker's or coordinator's output from a local socket. It drains
queued output even if the worker crashes. Before writing to a file at its 20 MiB limit, the writer
copies the last 20 MiB to `stdio-<name>.log.1` and starts the file over. If the socket fills, a
write can wait up to 100 ms. During shutdown a full socket drops output immediately so stop
hooks can finish.
If a writer exits unexpectedly, `main.jsonl` records the affected filename and exit code.
A foreground run prints to the terminal and has no such files, unless its terminal goes away.

A run that is ready deletes old logs in the background. Only run folders containing `main.jsonl`
or a numbered backup such as `main.jsonl.1` qualify. A folder goes when nothing in it changed
for 14 days. After that the oldest folders go
until the rest is under 2 GB. The folder of a live run and any folder containing MCAP, SQLite
or Rerun recordings stay and do not count toward the limit. A folder that changed in the last hour stays too, because its run may be starting.
`dimos log` no longer finds a deleted run. A Host does the same when it starts a fragment.

### `dimos list`

List all available blueprints. Built-in and external blueprints are grouped separately;
external names are read from installed package metadata without importing their target
modules.

```bash
dimos list
```

Example output:

```text
Built-in blueprints:
  unitree-go2
  unitree-go2-agentic

External blueprints:
  my-robot-stack.go2
  my-robot-stack.keyboard-teleop
```

### `dimos show-config`

Print resolved GlobalConfig values and their sources.

```bash
dimos show-config
```

### `dimos cache clean`

Remove caches generated by dimOS, including downloaded robot assets, prepared
URDFs, cooked scene meshes, the ament index, and the auto-downloaded Deno
runtime. All of these live under the platform-specific dimOS cache directory.

```bash
dimos cache clean
```

The command does not remove logs, recordings, datasets, configuration, or
third-party model caches. It refuses to run while a dimOS blueprint is active.

Before deleting anything, the command displays the cache root and every
top-level entry currently present. It then asks for confirmation with a default
of `No`. Pass `--yes` to skip the prompt in automation.

### `dimos spy`

Universal transport spy: a live table of every topic on every pubsub transport (LCM, Zenoh, or both), with per-topic message rate, bandwidth, size, and liveness.

```bash
dimos spy                     # everything, all transports
dimos spy --transport zenoh   # filter to one transport (repeatable flag)
dimos lcmspy                  # deprecated alias for: dimos spy --transport lcm
```

### `dimos login`

Device-code sign-in for the hosted platform; `dimos logout` and `dimos whoami` manage the stored key.

### `dimos data`

Upload recordings (or any file) to hosted storage and pull them back. See [Cloud data](/packages/app/docs/usage/cloud_data.md).

| Subcommand | Description |
|------------|-------------|
| `upload [PATH\|latest] [--since 1h] [--robot ID] [--kind KIND] [--chunk MB]` | Upload; no argument means the newest recording |
| `ls` | List uploads: id, date, kind, blueprint, topics, size, state |
| `pull [ID-PREFIX\|latest] [--dest PATH]` | Download to `downloads/`, sha256-verified |
| `status ID` / `quota` | Upload state and parts on server / storage quota |

### `dimos host`

Run this machine as a Host for [distributed runs](/packages/dimos-core/docs/usage/distributed/index.md). See [`dimos host`](/packages/dimos-core/docs/usage/distributed/cli.md).

## Agent & MCP Commands

### `dimos agent-send`

Send a text message to the running agent through the MCP server.

```bash
dimos agent-send "walk forward 2 meters"
```

Requires a blueprint that includes `McpServer` and `Agent`. The server publishes the text on `/human_input` on the active transport.

A successful send confirms publication, not that an agent received or processed the message.

### `dimos mcp`

Interact with the running MCP server. **Requires a blueprint that includes `McpServer`**, for example `unitree-go2-agentic`. The MCP server runs at `http://localhost:9990/mcp` by default (`--mcpserver.port` / `--mcpserver.host` after the blueprint name to override; `dimos mcp` and an `Agent` in the blueprint find the endpoint themselves).

To expose a module's [skills](/packages/dimos-agents/docs/capabilities/agents/index.md#skills) to an external MCP client, put the module and `McpServer` in the same blueprint. If you also want the built-in LLM agent, import `Agent` from `dimos.agents.agent` and add `Agent.blueprint()`.

The `demo-mcp-stress-test` blueprint pairs a module with the server:

```python
from dimos.agents.mcp.mcp_server import McpServer
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.demos.stress_test_module import StressTestModule

demo_mcp_stress_test = autoconnect(
    StressTestModule.blueprint(),
    McpServer.blueprint(),
)
```

Run `dimos run demo-mcp-stress-test` in one terminal. In another, `dimos mcp call echo --arg message=hello` prints `hello`. See the [Python client example](/packages/dimos-agents/docs/capabilities/agents/index.md#mcp) for the same call.
Running `dimos run mcp-server` alone does not load `StressTestModule` or its `echo` tool.

#### `dimos mcp list-tools`

List all available skills exposed by the MCP server.

```bash
dimos mcp list-tools
```

Returns JSON with tool names, descriptions, and parameter schemas.

#### `dimos mcp call`

Call a skill by name. When the server reports a failed tool call, this command and the `status`, `modules` and `agent-send` shortcuts print the diagnostic to stderr and exit with status 1.

```bash
dimos mcp call <tool_name> [--arg key=value ...] [--json-args '{}'] [--timeout SECONDS]
```

| Option | Description |
|--------|-------------|
| `--arg`, `-a` | Arguments as `key=value` pairs (repeatable) |
| `--json-args`, `-j` | Arguments as a JSON string |
| `--timeout`, `-t` | Seconds to wait for the tool. Default is 30 seconds. The client cuts off a skill that runs longer. |

```bash
dimos mcp call move_to --arg x=3.2 --arg y=-0.5
dimos mcp call move_to --json-args '{"x": 2.0, "y": 0, "relative": true}'
dimos mcp call observe
dimos mcp call land
```

#### `dimos mcp status`

Show MCP server status: PID, deployed modules, and skill names.

```bash
dimos mcp status
```

#### `dimos mcp modules`

List deployed modules and their skills.

```bash
dimos mcp modules
```

## Standalone Tools

These are installed as separate entry points and can be run directly without the `dimos` prefix.

### `humancli`

Interactive terminal for sending messages to the running agent.

```bash
humancli
```

### `lcmspy`

Deprecated alias for `dimos spy --transport lcm` (the LCM-only view of the spy). Prefer [`dimos spy`](#dimos-spy).

```bash
lcmspy
```

### `agentspy`

Monitor agent messages and tool calls.

```bash
agentspy
```

### `dtop`

Live resource monitor TUI: CPU, memory, and process stats. The cockpit shows the same data on its Stats tab (`Stats()` in `cockpit(pages=[...])`), which switches the monitor on by itself. For the TUI, start the run with `--dtop` so that it publishes the stats:

```bash
dimos --dtop --replay run unitree-go2
```

Then open the monitor in another terminal (`dimos top` is the same command, `q` quits):

```bash
dtop
```

Without `--dtop` on the run, the monitor only shows a hint to add it. A stack started with `--transport lcm` needs `dtop --transport lcm`.

### `dimos rerun-bridge`

Launch the Rerun visualization bridge as a standalone process (outside of a blueprint). It takes the bridge module's settings as flags or as `RERUNBRIDGEMODULE__*` environment variables, and serves the web viewer by default. Global options such as `--transport` are accepted after the command as well.

```bash
dimos rerun-bridge --rerun-open web --memory-limit 4GB
dimos rerun-bridge --transport lcm
RERUNBRIDGEMODULE__HOST=0.0.0.0 dimos rerun-bridge
dimos rerun-bridge --help
```

## Adding a Command

A command is a file in the `subcommands/` folder of its package, such as
`dimos/mapping/subcommands/map.py` for `dimos map`. Add the file and regenerate the
registry with `pytest packages/app/python/dimos/robot/test_all_blueprints_generation.py`. See
[CLI commands](/docs/development/packages.md#cli-commands).

## File Locations

| Path | Contents |
|------|----------|
| `~/.local/state/dimos/runs/<run-id>.json` | Run registry (PID, blueprint, args, ports). Used by `status`/`stop`/`restart`. Removed when the run exits. The next `dimos run` removes an entry that a run left behind, for example after a power cut, and ends the processes of that run. They get 50 s to stop their modules. |
| `logs/<run-id>/main.jsonl` (Git checkout) or `~/.local/state/dimos/logs/<run-id>/main.jsonl` (installed package) | Structured logs (main process + all workers). A later run deletes the folder after 14 days, or sooner when the logs pass 2 GB |
| `dimos_<time>_<pid>.jsonl` in the same `logs` folder | Structured logs of a command outside a run, when it logged something. A run deletes the file after 7 days |
| `stdio-coordinator.log` and `stdio-worker-<id>.log` next to `main.jsonl` | What each process of a daemon prints, or of a foreground run after its terminal went away |
| `state.json` next to `main.jsonl`, or `state-<host id>.json` for a fragment of a hosted run | The workers of the run: ID, PID, modules, and how a worker died. Rewritten when they change |
| `.env` in the checkout and in the working directory | Local config overrides (`ROBOT_IP=192.168.123.161`) |
| The checkout, or `~/.local/state/dimos/` (installed package) | Files given by a relative path or a bare name: a recorder's `db_path`, a map saved with `map_file`. Also `assets/teleop_certs/` and the SpatialMemory database in `assets/output/` |
