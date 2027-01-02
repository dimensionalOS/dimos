# Evals

## Terminology

- **Case**: a discrete scenario being tested. This specifies the prompt sent to the agent, the environment, and scoring functions for the final world state and agent response.
- **Environment**: this is either a dataset, a live simulation, or an image file being passed to the agent.
- **Suite**: a collection of cases.
- **Agent**: this is a wrapper that might contain an entire agent loop, a single request to an llm provider, and it may contain tools. Agents include our mcp client, pi, as well as a simple single-turn question/answer with no tools.

## Quick start (CLI)

```bash skip
# two documentation cases against the go2_short recording (needs OPENAI_API_KEY)
dimos evals run dimos.evals.suites.examples --agent dimos.evals.agents.question_answer

# same cases with observations withheld (the guessing ablation)
dimos evals run dimos.evals.suites.examples --agent dimos.evals.agents.blind

# same cases, the Pi coding agent over the recording as a file (needs pi on PATH)
dimos evals run dimos.evals.suites.examples --agent dimos.evals.agents.pi

# same cases, the dimOS agent through `dimos agent run` (needs Node.js 24 or 26 on PATH)
dimos evals run dimos.evals.suites.examples --agent dimos.evals.agents.dimos_agent

# list suites
dimos evals list
```

Every runner invocation writes one `~/.local/state/dimos/evals/run-*/` directory.

| file | what |
|---|---|
| `manifest.json` | immutable, versioned run inputs: source, ordered selected case IDs, explicit agent arguments, runner settings, and Git state |
| `results.jsonl` | one row per case, saved as the case ends: score, steps, tokens, seconds, `ended_by`, trajectory path, `recording`, the path of its recording from this directory (null without a robot), and `attached`, whether that robot ran before the case |
| `summary.json` | aggregate outcomes. A run that was stopped has none |
| `<case_id>/trajectory.json` | the run in Harbor's [ATIF](https://www.harborframework.com/docs/agents/trajectory-format) format
| `<case_id>/raw/NNN-request.json`, `NNN-response.json` | the exact payload sent to and received from the provider for every call |

For a case graded by `lifted`, a miss also prints the body's recorded peak and final rise.
If the peak was 66 mm and the final rise was 0 mm, inspect the frames around the peak and
after it. A peak of 0 mm means no rise was recorded. Neither reading tells you why.

The optional `lift` field in `results.jsonl` records both passes and misses. For `body`,
`peak_m` and `end_m` are heights in metres relative to the first valid pose. Only the final
rise earns credit, with full credit at `by_m`. The case sets its own pass threshold.
`peak_ts` is the first peak's recording timestamp in seconds, or null if the clock was
unreliable. A shared recording, a compound grade or fewer than two valid poses gives no
lift detail.

To generate deterministic image questions from recordings, see
[Visual Question Answering](/packages/app/docs/usage/vqa.md).

## Compare two runs

After a change, run the suite again and compare the two run directories:

```bash skip
dimos evals compare ~/.local/state/dimos/evals/run-<before> ~/.local/state/dimos/evals/run-<after>
```

Two simulated runs of the same pick, the first with the part 24 mm out of place:

```text
Safe to keep the change? Cannot tell yet: 1 passed this time, but the setup changed.
passed, cause unknown: 1
Changed: suite A_try_x+24mm -> A2_pass_normal_place.
PASSED, CAUSE UNKNOWN
  xarm_pick_cylinder
    SETUP CHANGED BETWEEN RUNS
    Before: missed. orange_cylinder started 24.0 mm from where it started in the later run
    After:  passed
    Photos: the start, BEFORE on the left and AFTER on the right
            ~/.local/state/dimos/evals/compare/<before>_<after>_<id>/001_xarm_pick_cylinder.png
    Next:   find out what moved orange_cylinder. Leave the motion alone for now.
            Do not credit your change for this pass: the start was different.
```

Whether a case passed is its own scorer's word, or the operator's. The recordings add what a score
cannot say:

- **Did the robot move at all?** If no joint did, the report says so first and does not credit the
  robot.
- **Did the setup move?** Each body tracked on `body_poses` is compared as it was just before the
  robot first moved. A shift of more than 1 mm or 1 degree is a changed setup. If a case missed or
  its result changed, and one of the runs has no such reading, the report says that it cannot tell.
- **Did something move after the robot stopped?** An object has 1 second to settle. If it then moves
  more than 4 mm or 10 degrees within a second, it may have dropped or been pushed, so a pass is not
  credited. A slower push goes unnoticed, because a loosely held part creeps too. An arm that still
  creeps to its last pose has not stopped yet.
- **Does the score count?** If a scorer uses the position of an object, its case is not measured, so
  neither broken nor fixed, when that object was lost before the robot stopped, when the clock jumped
  back so that its last reading is uncertain, or when the recording is more than a second shorter
  than the run. The same goes for a miss when the object was first seen after the robot had moved,
  and for a pass when it had risen by more than 4 mm before.

The report also shows what the two `manifest.json` files say was changed. If both runs of a case have
pictures of the start, and its result changed or its setup has to be checked by eye, it gets one
photo of both starts with a row for each camera. A picture from the first quarter second counts as
the start.

**Could it be luck?** One run of each cannot rule that out. [Several runs](#compare-several-runs) can.

A run that was stopped after its first case can be compared too. The cases it did not get to are told
as not run.

The answer is also saved in `compare/` next to the last AFTER run, for a viewer of the runs. The file
`<before>_<after>_<id>.json` has `before` and `after` (lists of run directory names, or of whole paths
if a name comes up twice), `folders` (all whole paths), `answer` (one line) and `report`. Comparing the
same runs again replaces it.

Only compare runs from people you trust. Opening a dimOS recording can run code that was saved in it,
as with a Python pickle.

What it cannot see:

- Whether the robot moved at all, if its recording has no `coordinator_joint_state`, as with a Go2.
- What happened in a case with `attach=True`, because the recording covers more than that case. It
  compares the results and checks whether the grader saw the object. For attached runs,
  `missing_bodies` in `results.jsonl` lists the bodies the grader could not find. Without
  that field, comparison can only check whether they appear anywhere in the recording.
- Whether a motion was the agent's. If an arm goes home at startup or shutdown while its joints are
  recorded, the report takes that for the start or the end of its work.
- A moved camera or other light, except in the photos of the start.
- Objects the suite does not track, where the robot itself started, and who moved a part while the
  robot was moving.
- When the robot let go, if its tool is not one of the joints in `coordinator_joint_state`. A part
  released by a vacuum cup looks as if it moved by itself.
- Anything about the setup in a question about an old recording, which has no robot. For those cases
  it compares only the results.

## Compare several runs

Run the suite at least three times before the change and three times after. A case with fewer than
three completed runs on either side doesn’t count toward confirming a verdict. The report keeps
“Better” or “Worse” only if the other cases support the same verdict on their own.

Put `vs` between the groups. Substitute your six actual run folders for the names below.

```bash skip
dimos evals compare run-A1 run-A2 run-A3 vs run-B1 run-B2 run-B3
```

Three made-up runs of three cases on each side:

```text
Safe to keep the change? Better by more than chance. 3 of 9 passed before, 7 of 9 after.
As large a gain comes up in only 1 of 20 ways to sort these runs into before and after.
Check bowl first: 3 of 3 passed before, 1 of 3 after.
Changed: grip_force 20 -> 35.
```

The command counts how many cases each run passed. If the change did nothing, any of these runs could
just as well have come before it. So it sorts them into before and after in every other way too, and
says "better" only if at most 1 in 20 of these ways has as large a gain, or "worse" if at most 1 in 20
has as large a loss. With more than ten runs of each there are too many ways, so it takes the real one
and 199,999 random ones. It sorts whole runs, because a bumped camera spoils every case of a run: 48
misses and then 48 passes can be one bad run and one good one.

- **How many runs?** Decide that beforehand. Looking again after every new run gives luck more tries.
  In random trials with 48 cases and a change that did nothing, a look after each run from the third to
  the tenth said "better" in 13 of 100, and one look after the tenth in 5. A change that takes nine
  cases from 70 to 95 % shows in half of the trials with three runs of each, and in 84 of 100 with five.
- **In which order?** In turn, if you can. If all runs before the change come first, whatever drifts,
  like the light or a worn gripper pad, looks like your change.
- **What is left out?** A result that was not measured, and one whose objects started elsewhere than in
  most runs of that case. The report lists them and counts them against a verdict: for "better", as
  passes before the change and misses after it. That takes more runs: with one result in ten missing,
  the gain above shows in 26 of 100 trials with five runs of each, not in 84. A finish with help counts
  as a miss. Cases that not every run has are not compared.
- **When can it not tell?** If there is no usual start to compare with, as without a tracker or with
  parts that are placed by hand. Or if no run before the change shows a start, as when the robot
  never moved. The report then says that the setup could not be compared, and why. A question about
  an old recording has no setup, so it needs none.
- **Which case first?** With several cases, the report names the one that lost the most, if any did. To
  see what happened in it, compare one run of each.

## Baseline without dimOS versus dimcode + dimOS

For the product comparison, run `PiAdapter` with `no_dimos=true` against `DimcodeAdapter`
with the **same model**. The baseline keeps Pi's normal tools, the internet, pip, git and any
public SDK; the only thing withheld is dimOS.

```bash skip
dimos evals run dimos.evals.suites.examples --agent dimos.evals.agents.pi \
  --set no_dimos=true --set model=gpt-6-astra --set thinking=medium \
  --set max_steps=250 --set max_output_tokens=4096

dimos evals run dimos.evals.suites.examples --agent dimos.evals.agents.dimcode \
  --set model=gpt-6-astra --set thinking=medium \
  --set max_steps=250 --set max_output_tokens=4096
```

The same switches compose with the tool allowlist and an explicit keyword list, so a
restricted or differently guarded baseline is one flag away:

```bash skip
# Bash and grep only, no dimOS
dimos evals run dimos.evals.suites.examples --agent dimos.evals.agents.pi \
  --allow bash,grep --set no_dimos=true --set model=gpt-6-astra

# full Pi toolset, dimOS available, but any tool call naming a vendor SDK is denied
dimos evals run dimos.evals.suites.examples --agent dimos.evals.agents.pi \
  --exclude unitree_sdk2py,go2_webrtc --set model=gpt-6-astra

# no tools at all: the model answers from the prompt
dimos evals run dimos.evals.suites.examples --agent dimos.evals.agents.pi \
  --allow "" --set model=gpt-6-astra
```

`no_dimos` is a field of the shared `SubjectConfig`. Agents that are dimOS, dimcode, the dimOS agent and the native `Agent`, reject it; tool-less agents satisfy it as they are. For Pi it does four things. Pi runs with a `PATH` that has no dimOS executable or checkout
venv, no `PYTHONPATH` and no `DIMOS_*` variables, so `import dimos` and `dimos` fail. A robot
is exposed as live topics through `raw-robot-bridge` (below) and nothing else: no recording,
no MCP tool listing, no `dimos mcp call` guidance. `excluded_keywords` defaults to
`dimos, dimensionalos`, which denies any tool call that mentions them. And for `Dataset` cases,
which ask about an existing recording with no robot running, the selected observations are
exported as plain files, lossless PNGs, XYZ/RGB CSVs and JSON primitives with a manifest,
because the memory store needs dimOS to read.

`PiAdapter` uses Pi's stock loop, provider support, tracing, limits and cleanup; `no_dimos`
changes only what it is handed. For a `Dataset` case the baseline receives selected point
coordinates and colors as CSV, camera frames as lossless PNG and primitive observations as
JSON, with timestamps and hashes; no `agent_encode` summaries, labels, semantic tags or the
original database. For a robot case it receives the raw topics and `ROBOT.md`. Dimcode
receives the same selected observations through the dimOS store, the robot through `DIMOS.md`, and
keeps its production tools and skills. Representation and delivery differences between the
arms are part of the comparison and belong in the report.

The baseline runs on the host with the host's system packages; record their versions when
freezing a pilot, this is not a pinned container image. Neither arm may receive task-specific
solutions or hidden truth, and dimcode's production environment must not be able to reach
graders or reference data.

### Keyword guard

`excluded_keywords` is shared `SubjectConfig`; set it with `--exclude dimos,dimensionalos` or
`--set excluded_keywords=[...]`. Before a tool runs, the shared Pi extension matches the call's
arguments, lowercased, against each keyword as a whole token: `import dimos`, `/opt/dimos/x`,
`dimos_viewer` and `github.com/dimensionalOS/dimos` hit; `dimosaurus` does not. The run's own
workspace and config paths are stripped first, so a case directory under `~/.local/state/dimos`
is not a hit. A denied call never executes; the model receives
`Tool call denied: its arguments mention the excluded keyword "dimos"...` and continues. The
guard reads arguments only: reasoning or answers that mention dimOS are untouched, and so is
tool output. Denied calls are counted in the trajectory's `extra.blocked_calls`. Pi and dimcode
both enforce it; single-call agents have no tools to guard.

After the run, the runner re-checks executed calls (denied ones are recognised by their result
text) and marks a trial `invalid: ...` in `error` if a keyword got through, for example a
misconfigured extension. Invalid trials count as errors in the summary; report them separately.

### Raw robot topics

A suite composes the `raw-robot-bridge` module and sets `Sim(raw_bridge=True)`. The bridge republishes the
robot connection's streams as plain Zenoh topics on a per-run loopback port (an attached dimos
uses `tcp/127.0.0.1:7448`), a peer with multicast and gossip scouting off, so a subscriber sees these keys and none of dimOS's own bus:

```
robot/camera/jpeg        JPEG bytes per frame; attachment {"t": unix_seconds}
robot/lidar/xyz_f32      float32 little-endian (N,3) metres in the lidar frame; attachment {"t": ...}
robot/odom/json          {"t","x","y","z","qx","qy","qz","qw"}, base_link in the odom frame
robot/camera_info/json   {"width","height","K"}, republished periodically
robot/cmd_vel/json       subscribed: {"vx","vy","wz","t"}; clamped to 1.0 m/s and 1.5 rad/s, held for t seconds (max 2), then stop
```

These are the topics a Go2 produces. Every stream the bridge understands is optional, so the
same module serves an arm when its blueprint provides them: joint state (with the measured TCP
pose and a 0-1 gripper opening) on `robot/arm/state/json`, wrist depth and camera pose, and
`robot/arm/twist/json` / `robot/arm/gripper/json` commands that drive the coordinator's
`eef_twist` and gripper tasks. Robot-specific settings (camera and TCP frames, gripper joint and
range) live in the robot's blueprint: `xarm-sim` composes a configured bridge and gets its TCP
pose from the coordinator (`publish_frame_poses`); the Go2 suites list `raw-robot-bridge` with its
defaults.

Every suite with `raw_bridge=True` names its `ROBOT.md` template as `raw_guide`: `RAW_README`
for the Go2, `RAW_ARM_README` for arms; a suite appends its robot facts (`XARM7_NOTES`).

That is the surface a vendor SDK exposes: sensors out, body velocity with a deadman in. Nothing
above the connection (map, costmap, planner, `move_to`, memory) and nothing beneath it (simulator
state, scene assets). The baseline agent gets a `ROBOT.md` describing the endpoint and builds
whatever it needs from there. The bridge is inert for the dimcode arm, which keeps both
simulator launches identical. On real hardware there is no bridge: the baseline gets the
robot's address and uses the vendor SDK directly, while dimOS records through its own connection.

Budgets: building a recorder, a map and a navigator from live topics is long-horizon work; start
at 250 requests and an hour per case for both arms.

### Shared Pi runtime

Use the same model, reasoning setting, output cap, case selection and timeout
for each harness. Pi and dimcode use Pi's provider SDKs and built-in model
registry; model capabilities and prices are not redefined by dimOS. Pin the
same Pi version in both installations. The integration uses Pi 0.85.1 and
dimcode's local gateway protocol (`0.1.0-next.2` / `0.1.0-next.3`).
`DimcodeAdapter` extends `PiAdapter`, overriding gateway startup, session
configuration and event transport. Provider setup, budgets, tracing and
cleanup remain shared. No second model loop or SDK wrapper is introduced.

To compare another model, change both commands together: `model=gpt-5.6-sol`,
or `provider=anthropic` and `model=claude-fable-5-1`, or `provider=google` and
`model=gemini-4-argon`. Each provider needs its own key: `OPENAI_API_KEY`,
`ANTHROPIC_API_KEY` or `GEMINI_API_KEY`.

`cli=` selects a specific Pi or dimcode executable. `OPENAI_BASE_URL`,
`ANTHROPIC_BASE_URL` and `GOOGLE_BASE_URL` optionally override the upstream endpoints. API keys stay
in process environment variables; a shared Pi extension registers the trace
proxy URL and key variable through Pi's provider API. It also applies output
caps and tool selection. No installed registry files are read or rewritten.
Request traces omit authentication headers.

Per-case adapter configuration lives under `dimos.constants.CONFIG_DIR / "evals"`;
temporary gateway sockets use `CACHE_DIR / "evals"`. Home, XDG config/state/cache
and Pi's agent-directory settings are inherited. Both adapters start new sessions
with a copy of the selected recording observations. Pi retains its stock system
prompt with shared case guidance appended. Dimcode retains its production prompt, skills,
MCP integration and rendering tool; shared case guidance accompanies the user
instruction. Each case starts and stops its own dimcode gateway and session.
An existing personal gateway is never attached. Dimcode retains its production
skills; its tools can be restricted with the shared allowlist.

Freeze code/data, record runtime versions, balance execution order, repeat
each case and retain failed trials before interpreting the comparison.

### Tool selection

`allowed_tools` belongs to the shared `SubjectConfig`. Use `--allow bash,grep`
on `dimos evals run` or `PiAdapter(allowed_tools=("bash", "grep"))` in Python.
Omit the option to keep the adapter's native defaults; `--allow ""` disables all
tools. Exact tool names are required. Unknown names, duplicates and conflicting
`--allow` / `--set allowed_tools` inputs are errors. The manifest retains the
requested allowlist, and raw requests retain the actual provider schemas.

Pi and dimcode share a Pi extension that selects active tools and blocks excluded
calls. Pi also passes the selection to its CLI. The dimcode adapter verifies that
the extension applied the selection before sending the first prompt. Native MCP
names are those advertised by dimcode, including its endpoint prefix and suffix.
The production MCP-client adapter does not yet implement filtering and rejects
explicit allowlists; single-call agents accept only an empty list or defaults.
Adapters must enforce selection or reject it, never silently ignore it.

Tool selection is independent of what an allowed tool can reach: `--allow bash` still permits any
program on the shell's PATH. Use `no_dimos` to keep dimOS off that path.

### Reading the metrics

- `model_turns`: assistant model responses represented in the trajectory.
  `steps` also includes the initial user instruction.
- `request_attempts`: recorded HTTP requests, including retries. A failed
  attempt can have no assistant response, so this can exceed `model_turns`.
- `tool_calls`: calls requested by those model responses.
- `agent_duration_s`: adapter execution, including recording export, provider
  setup and agent cleanup. `duration_s` additionally includes environment
  startup, settling, teardown and grading.
- Prompt tokens include cache reads and writes; completion tokens include
  reasoning when reported by the provider. `cached_tokens` means cache reads.
- Pi/dimcode `cost_usd` is Pi's registry-based estimate, not a billing receipt.
  Unknown costs remain null (or omitted in ATIF), never a fabricated zero.
  Totals cover recorded assistant responses; interrupted requests may have
  unreported usage. Keep raw attempts when auditing spend.

`mean_score` and `pass_rate` skip `error` rows; `n` and `errors` still count
the whole suite. An agent error preserves completed
steps, returns `ended_by=error`, and cannot pass. The runner saves a returned
trajectory before environment teardown so teardown failures retain evidence.
Raw requests preserve the actual tools/schemas used on each call; the ATIF
agent metadata includes the latest recorded definition for each tool name.

## Your first eval, end to end

Build a tiny SQLite recording using the same Store/Stream API as the robot's
Recorder (see `dimos/memory/intro.md` for the full Stream API):

```python session=evals ansi=false no-result
import os
from pathlib import Path

os.environ["DIMOS_LOG_LEVEL"] = "WARNING"  # keep doc output stable

from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import make_vector3

Path("/tmp/evals_intro.db").unlink(missing_ok=True)
store = SqliteStore(path="/tmp/evals_intro.db")
odom = store.stream("odom", PoseStamped)
for i in range(20):
    odom.append(
        PoseStamped(position=make_vector3(float(i), 2.5, 0.0),
                    orientation=Quaternion(0, 0, 0, 1), frame_id="world"),
        ts=1000.0 + i,
    )
store.stop()
```

A case is one Python literal. `Dataset(..., select=...)` takes a tuple of callables that
receive the opened `Store` and return the `Stream`s the recording holds for
this case: anything the Stream API expresses (windows, filters, single
frames). `grade` reads the agent's final answer:

```python session=evals ansi=false no-result
from dimos.evals.environments.dataset import Dataset
from dimos.evals.scorers import first_number, within
from dimos.evals.types import EvalCase

case = EvalCase(
    id="how_far",
    inputs="How far along x did you travel, in meters?",
    environment=Dataset("/tmp/evals_intro.db", select=(lambda s: s.streams.odom,)),
    # model text -> float, graded: 1.0 exact, linear to 0 at ±1m
    grade=lambda o: within(1.0)(19.0, first_number(o.trajectory.final_answer)),
)
```

Pick an agent and run. `QuestionAnswer` puts `agent_encode()` of every
selected observation (by default, at most 8 per stream, spread evenly) in front of the
question and makes one model call. `chat_model=` injects any LangChain chat
model. Here it is a canned fake so this document runs offline; drop it to use
the agent's `model` with the production construction:

```python session=evals ansi=false
from langchain_core.language_models.fake_chat_models import FakeListChatModel
from dimos.evals.agents.question_answer import QuestionAnswer
from dimos.evals.runner import EvalRunner, summarize

agent = QuestionAnswer(chat_model=FakeListChatModel(responses=["about 19 meters"]))
result = EvalRunner().run([case], agent)[0]
print(f"score={result.score} passed={result.passed} answer={result.final_answer!r} steps={result.steps}")
s = summarize([result])
print(f"n={s.n} mean={s.mean_score} pass_rate={s.pass_rate} errors={s.errors}")
```

```results
score=1.0 passed=True answer='about 19 meters' steps=2
n=1 mean=1.0 pass_rate=1.0 errors=0
```

That's the whole loop: environment -> agent -> trajectory + artifacts ->
grade -> run dir. ``mean_score`` and ``pass_rate`` skip cases with ``error``
(preflight, crash); ``n`` and ``errors`` still count the whole suite.

To run your cases through the CLI, put them in an importable module with
`SUITE: Suite = [case]`, importing `Suite` from `dimos.evals.types`.

## Agents

Agents live in `packages/app/python/dimos/evals/agents/`, one per file. `--agent` takes the
module path; `--set field=value` sets an agent option, e.g.
`--set frames_per_stream=16` for `QuestionAnswer`. In Python, pass the same
options to the constructor: `QuestionAnswer(frames_per_stream=16)`.
CLI values are parsed as JSON when possible; quote lists as shown below.

**Tools.** The case's blueprint decides how the agent reaches the robot.
`DimSimEnvironment(blueprint=...)`, `HabitatEnvironment(blueprint=...)`,
`MujocoEnvironment(blueprint=...)` or `HardwareEnvironment(blueprint=...)` supplies
the robot stack. When the blueprint lists `mcp-server`, its skill containers are the
agent's MCP tools. Without it, the robot case is a Python API case: the agent gets
`DIMOS.md`, a guide to driving the running system with `Dimos.connect()`
(`dimos/evals/guide.py`, listed as the `robot` file), and drives the robot from Python. An agent that can only work through MCP declares `requires_mcp = True`
(the MCP client and the dimOS agent do), and the environment then adds `mcp-server`
to the launch. The MuJoCo manipulation suites are Python API cases.
There is no tool filter. The agent's `modules` list is appended to the
launch command (`dimos run <blueprint> <modules>`), and `autoconnect` dedups
anything shared with the case, so `--set 'modules=["unitree-go2-agentic"]'` adds
the whole shipped agentic stack. On a `Dataset` case the agent's `modules`
are the whole launched stack (`dimos run <modules>`, no simulator or robot
underneath), torn down with the case. Configure those modules to read the
recording if their tools need it. `Dataset(mcp_url=...)` attaches an
already-running dimos instead. To
compare two tool sets on one task, run the suite twice with different
`--set modules=...`; each `trajectory.json` records the tools exposed.

**Files.** An environment produces artifacts, files by name such as `recording`.
The grader gets all of them. The agent gets only the ones named in the
environment's `agent_artifacts`: by default the `recording` for simulators and
the `image` for `ImageFile`. A `Dataset` names none, since its `recording` is
the whole dataset and the agent is given the `select`ed streams instead. A file
that holds answers, like Habitat's episode metadata with its prop positions,
stays with the grader. Pass `agent_artifacts=(...)` to the environment to
change it.

**Limits.** The case's `timeout_s` sets the time budget for the agent and
subsequent motion settling. `AgentAdapter` returns what it has when its
wait expires, marked `timeout`; `QuestionAnswer` and `Blind` rely on the
model provider's timeout. Environment startup has a separate
`launch_timeout_s`. Pi, dimcode and the dimOS agent bound model HTTP requests with `max_steps`
(including retries), and optionally cap output per request with `max_output_tokens`.
There is no aggregate token or dollar cap; usage is recorded when the agent supplies it.

**Observation encoding.** Each agent class hard-codes how the recording
reaches the model. `QuestionAnswer` calls `agent_encode()`; no other agent
does. Sending observations a different way means writing a new agent class.

**The dimOS agent.** `DimosAgentAdapter` sends each case to `dimos agent run --json`,
which starts a gateway of its own. That gateway keeps its config under
`CONFIG_DIR / "evals"`, its `agent.sqlite` and `gateway.log` under `agent-state/` in the
case directory, and its socket in a temporary directory, so it never attaches to your
gateway. When the case has a robot, the gateway links to the case's `McpServer`, which
the environment adds when the blueprint has none, and
`dimos agent load` adds `HarnessRuntime`, plus a relay bridge when there is none, to the
system it reaches on the transport bus. Without a robot, it dials a local port that nothing
serves. A `models.json` in its config sends every model request through
the trace proxy, so `raw/` holds each request and response, and it carries
`max_output_tokens` as the model's output cap. The agent keeps its own system prompt,
tools and skills, and the case guidance travels in the user message. It rejects
`allowed_tools`, `no_dimos`, `skills` and `excluded_keywords`, and a `max_tool_seconds` you
set, since its `bash` has no per-call time limit. The case's cleanup stops the gateway and its
commands.

## Scoring

Scores are floats in `[0, 1]`; `passed = score >= threshold`, the case's own
pass bar (`EvalCase.threshold`, default 1.0). Scorers are
plain functions that compose inside `grade`:

```python session=evals ansi=false
from dimos.evals.scorers import choice, exact, first_number, ramp, within, yes_no

print(exact("yes", "yes"), within(2.0)(10.0, 11.0), ramp(1.0, band=2.0))
print(first_number("around 12.5 m"), yes_no("Yes, clearly."), choice(["chairs", "sofas"])("Mostly chairs."))
```

```results
1.0 0.5 0.5
12.5 yes chairs
```

- `exact`: equality. Pair with a parser (`yes_no`, `choice(options)`, `int`) so
  formatting noise doesn't fail a correct answer.
- `within(band)`: graded numeric credit. 1.0 exact, 0.5 halfway, 0 outside.
- `ramp(distance, band)`: same ramp over meters. Msg types support arithmetic,
  so physical graders stay one-liners.
- `judge(rubric)`: LLM-as-judge with partial credit, wrapping the
  langchain/openevals standard.
- `o.trajectory` carries `steps`, `final_metrics`, `extra.ended_by`:
  "under N tokens" or "did not hit `max_steps`" as a pass criterion is the
  grader reading it.

A grader that raises (an unparseable reply, a missing stream) makes that case
an **error**, not a score; the run continues.

## Live environments

`LiveEnvironment` is the abstract base for environments that launch dimos with a
robot. `Sim` is its simulator branch: use `DimSimEnvironment` for DimSim,
`HabitatEnvironment` for Habitat or `MujocoEnvironment` for MuJoCo.
`HardwareEnvironment` runs a real robot (see Hardware below).

`DimSimEnvironment` sets `GO2CONNECTION__DIMSIM__SCENE` and launches `dimos --simulation dimsim --record run
<blueprint> <modules>`, waits until dimos answers (and its `McpServer`, when it has one),
runs the case's `setup`, and hands out the
recording that `--record` writes (`recordings/<run-id>/memory.db`). The run
ends when the agent finishes or `timeout_s` hits, the environment stops, and
`grade` reads the recording once. `recording(o)` opens it:

```python session=evals ansi=false no-result
from dimos.evals.environments.dimsim import DimSimEnvironment
from dimos.evals.environments.lib.recorded_poses import last_pose
from dimos.evals.scorers import ramp
from dimos.evals.types import EvalCase, recording
from dimos.msgs.geometry_msgs.Vector3 import Vector3

BED = Vector3(-3.567, -1.332, 0.0)


def ended_near_bed(o):
    store = recording(o)
    try:
        position = last_pose(store.streams.odom).position
    finally:
        store.stop()
    on_floor = Vector3(position.x, position.y, 0.0)  # the height may be unknown
    return ramp((BED - on_floor).length(), band=2.0)


go_to_bed = EvalCase(
    id="go_to_bed",
    inputs="go to the bed",
    environment=DimSimEnvironment(
        blueprint=["unitree-go2", "unitree-skill-container"],
        scene="apartment",
    ),
    grade=ended_near_bed,
    timeout_s=180.0,
)
```

```bash
dimos evals run dimos.evals.suites.dimsim_house --agent dimos.evals.agents.agent_adapter --set 'modules=["unitree-go2-agentic"]'
```

The recording holds the whole history, so "never left the zone" is `min` over
the `odom` stream in the grader, and "coverage per meter driven" fuses the
recorded `lidar` and integrates `odom`.
`DimSimEnvironment(blueprint=[], attach=True)` drives an
already-running dimos (start it with `--record`) instead of launching one.

For Habitat, select a downloaded dataset and its scene handle on the environment:

```python session=evals ansi=false no-result
from dimos.evals.environments.habitat import HabitatEnvironment
from dimos.simulation.habitat.constants import HM3D_EXAMPLE_DATASET_CONFIG

habitat_environment = HabitatEnvironment(
    blueprint=["habitat-nav", "observe-skill"],
    scene_dataset_config=str(HM3D_EXAMPLE_DATASET_CONFIG),
    scene_id="00861-GLAQ4DNUx5U",
    seed=0,
)
```

Pass this environment to an `EvalCase`. Habitat requires a fresh launch and
does not support `attach=True`. It waits for fresh RGB and odometry and records
episode metadata alongside the recording. Its recording topic selection includes
sensor streams and navigation streams supplied by the composed blueprint.
The metadata's `point_cloud_source` describes how Habitat scans are generated
(depth unprojection), not whether scan publication is enabled.

For MuJoCo, the blueprint brings its own `MujocoSimModule` and scene, so the
environment only launches `dimos --simulation mujoco --record run <blueprint>
<modules>` headless; `MUJOCOSIMMODULE__HEADLESS=false` in the shell opens the viewer on
Linux. Manipulation graders need ground-truth object poses:
`tracked_bodies` names free bodies in the MJCF, and the simulator publishes
`world -> <body>` on its own `body_poses` stream, kept off `tf`. The `lifted` scorer
reads the recorded poses in the order they were saved.

```python session=evals ansi=false no-result
from dimos.evals.environments.mujoco_sim import MujocoEnvironment
from dimos.evals.scorers import lifted

lift_red_cube = EvalCase(
    id="lift_red_cube",
    inputs="Pick up the red cube and hold it in the air above the table.",
    environment=MujocoEnvironment(
        blueprint=["xarm-perception-sim"],
        disable=("rerun-bridge-module",),
        tracked_bodies=("red_cube", "blue_cube", "orange_cylinder"),
    ),
    grade=lifted("red_cube", by_m=0.05),
    timeout_s=600.0,
)
```

A fixed-base arm has no odometry, so readiness waits for fresh `color_image`
and `coordinator_joint_state` plus a pose for every tracked body, and settling
waits until every joint is slower than `at_rest_rad_s`. Floating-base robots
still settle on `odom`. The recording keeps color, camera info, joint state,
`tf` and `odom`; depth frames are float32, which the JPEG recorder rejects. `module_env` passes extra
`MODULE__FIELD` overrides to the launched dimos, which beat blueprint-pinned
values, so a case can retune a module without a new blueprint. `scene` selects a full MJCF, robot included, for `xarm-perception-sim`: it sets `mujocosimmodule.address`, and the coordinator's simulated arm attaches to that scene. `base_height` sets the planning model's
existing `base_pose` to world `(0, 0, height)` with identity orientation. Without it,
the robot's configured base pose is retained (0.12 m for the default xArm scene).
`dimos.evals.suites.mujoco_xarm` is the xArm7 table scene with the perception
modules disabled: pick up the orange cylinder, then put the red cube in the blue bowl.

`dimos.evals.suites.mujoco_xarm_pick` evaluates an orange cylinder lift in the default
scene using plain robot commands and observations (see Raw robot topics). Run it
with Pi and `--set no_dimos=true --set max_steps=120`.

`dimos.evals.suites.robosuite` provides six manipulation cases using
recorded body poses. See `README.md` in the downloaded `robosuite` data
package for tasks, scene setup and usage; use `--tags <scene>` to select a case.

### Hardware

`HardwareEnvironment` runs a real robot the same way: it launches `dimos --record
run <blueprint> <modules>` without `--simulation`. It needs an operator at an interactive terminal; preflight refuses to start without one.

- Before each case, wait for the readiness prompt to name the task. Type `start`
  only when the scene is reset, the robot is ready and the area is clear. Type `n`
  to skip without starting the robot. The case counts as an `error`
  (`operator did not confirm the robot is ready`). Any other reply, including
  `y`, `yes` or a blank line, repeats the question for the same task.
  The code never moves the robot to reset it.
- When the case ends, `stop_tool` (for example the arm's `cancel` skill) halts motion
  in place. There is no move back to home. dimos then stops the way `dimos stop` does
  (`graceful_stop`, on by default for hardware), so every module's `stop()` runs: the Go2
  lies down, and drivers disconnect.
- `human(task)` grades the run once dimos has stopped. Wait for the grading prompt to
  name the task, then answer `a` (yes, alone), `h` (yes, with help), `n` (no) or `u`
  (couldn't tell). Retries show the same task and choices. Any touch of the robot, the
  part or the table while the robot is working counts as help. Only `a` is a pass, whatever the
  case's `threshold`. `u` is saved
  as an `error`, because the run then says nothing about the robot. The answer is saved as
  `operator_answer`, and `summary.json` counts `helped` and `unknown`.

`dimos.evals.suites.hardware_xarm7` (pick up a cup, at speed scale 0.3) and
`dimos.evals.suites.hardware_go2` (walk forward and turn around) hold one case each,
so one run is one robot and one scene. Keep the e-stop within reach. The robot's
address reaches the launched dimos through the environment: `ROBOT_IP` for the Go2,
and `XArmConnection`'s `ip` for the xArm:

```bash
ROBOT_IP=192.168.123.161 dimos evals run dimos.evals.suites.hardware_go2 --agent dimos.evals.agents.pi
XARMCONNECTION__IP=192.168.1.185 dimos evals run dimos.evals.suites.hardware_xarm7 --agent dimos.evals.agents.pi
```

## Running

- **CLI**: `dimos evals run <dotted.suite> --agent <agent-module> [--set model=gpt-4o] [--tags nav] [--limit 5]`.
  The exit status is 1 when a case errored or no case matched the selection.
  A case that scored below its threshold is a measurement, not an error, and
  leaves the status at 0.
- **Docker**: add `--docker` to run that eval in a fresh, detached container
  from the eval image, one per invocation, any number side by side on one
  host. The command returns once the container has started, so its exit
  status says nothing about the eval. Setup, GPU rendering and an EC2 runbook
  are in [`evals-docker.md`](/packages/app/docs/usage/evals-docker.md).
- **Python**: `EvalRunner().run(SUITE, agent, tags=frozenset({"encoding"}))`
- **pytest**: suites are importable lists. Use
  `@pytest.mark.parametrize("case", SUITE)` and assert on `passed`
  (skip live-model tests when `OPENAI_API_KEY` is unset).
- **MCP**: the `EvalModule` skills `run_evals` / `list_eval_suites` /
  `list_eval_agents` return the summary + run dir, so a coding agent can run
  evals, grep trajectories, edit prompts/encodings, and run again.
- **Blind ablation**: run every new suite with
  `--agent dimos.evals.agents.blind` once before trusting it. A case that still
  passes blind is guessable; fix its distractors. `manifest.json` records which
  agent ran, so blind and sighted runs never get mixed up.
- **Preflight**: before anything runs, every case is checked against the
  agent. A missing stream fails with `"No stream 'lidar'. Available: [...]"`,
  a mismatched environment/agent pair with what's missing. Errors are per-case;
  one broken case never kills a run.

Direct `EvalRunner.run(cases, agent)` calls still write a manifest, but mark source and agent
provenance unavailable because arbitrary objects do not identify importable factories. The shipped
CLI and MCP entry points provide that provenance explicitly.
