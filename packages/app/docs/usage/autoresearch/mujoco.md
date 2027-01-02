# Autoresearch on a simulated arm

The Metal blueprint supplies a MuJoCo scene, motion planner, recorder and judge. Its module runs each candidate through the [shared autoresearch session](/packages/app/docs/usage/autoresearch/index.md). The evaluator returns a binary score, the judge's explanation, trace and episode information. The original MCP tools accept Python programs using the arm API below.

## The program contract

```python no-result
import math  # the only allowed import


def run(robot, task):
    cube = robot.scene.objects(["cube"])[0]
    x, y, z = cube.position
    robot.scene.clear(cube.id)
    robot.gripper.open()
    robot.arm.move_pose([x, y, z + 0.10], [math.pi, 0.0, 0.0])
    robot.arm.move_linear(dz=-0.10)
    robot.gripper.close()
    robot.arm.move_linear(dz=0.10)
```

`task.text` is the task in words. The program never sees the judge or any
score. Submission checks import statements. The candidate interpreter
provides `math` and the robot API. The operating system confines the interpreter
before it reads the submitted source. Motion calls block and
raise `RobotCallError` (with a `status`) when planning or execution fails;
the program may catch it and try another way.

| `robot.` | Does | Backed by (live) |
|---|---|---|
| `arm.joints()` | joint positions, radians | `Arm.joints` |
| `arm.pose()` | end-effector position (m) and xyzw quaternion | `Arm.pose` |
| `arm.move_joints(positions)` | planned move to joint positions | `Arm.move_joints` |
| `arm.move_pose(xyz, rpy or quaternion)` | planned move; orientation optional | `Arm.move_pose` |
| `arm.move_linear(dx, dy, dz)` | straight-line translation, metres | `Arm.move_linear` |
| `arm.home()` | the home preset | `Arm.home` |
| `gripper.open()` / `close()` | fully open or closed | `Arm.open_gripper` / `close_gripper` |
| `gripper.set(x)` | opening as a fraction of travel, 0 closed to 1 open, on any robot; `gripper.range()` gives (0.0, 1.0) | `Arm.set_gripper_position` |
| `scene.objects(words)` | detected objects: id, name, position, size | the scene module's `scan` (`ObjectSceneSpec`) |
| `scene.clear(object_id, margin=0.03)` | leave that object, plus `margin` metres on every side, out of the obstacle map: the map treats every object as an obstacle, so clear each object you will touch or put something into; clears add up | the map's box filter `set_box` |
| `scene.restore()` | put every cleared object back in the map | the box filter `clear_box` |
| `observe()` | saves a keyframe, returns its path | an `Observer` |
| `log(text)` | a line in the trace | the trace |

This is program API version 2 (`API_VERSION`); `API_REFERENCE` is the same
table as text, shown to the coding agent and exported with each skill.
Every call is appended to `trace.jsonl` as one JSON line: time, call, args,
status (`OK`, `PLANNING_FAILED`, `EXECUTION_FAILED`, `TIMEOUT`, `RAISED`), a
short result, duration, and for motion calls the keyframe saved before and
after.

## Running a program

`run_program(program_path, run_dir, task, timeout_s, backend_factory, env)`
starts a trusted backend process with the supplied bus environment. It runs the
candidate in a separate `python -I -S` process with an empty environment.
The candidate receives the task and source over a pipe and can request the robot
operations listed above. The backend owns the bus connection, keyframes and trace.

Linux requires `libseccomp.so.2`. macOS uses its system sandbox. The runner
stops before executing the candidate if confinement cannot be installed.
Before that, on submit and again in the candidate process, a program is refused when it
uses a name starting with two underscores, a frame attribute, a class pattern in `match`,
or a builtin such as `getattr`, `eval` or `open`.
The `backend_factory` argument names a Python factory that accepts the trial directory.

- `dimos.manipulation.code_policy._test_helpers:fake_backend` for tests:
  moves are bookkeeping, every word finds one object, frames are blank PNGs.
- `LIVE_BACKEND`, `dimos.manipulation.code_policy.backend:backend`, for a
  running stack: it attaches through `Dimos.connect()`, `Arm.from_app`, the
  object-registration module and the map's box filter, and writes keyframes
  from the `color_image` stream. Configure the object localizer to report poses
  in the arm planning frame, `world`.

Candidate prints go to `program.log`. On normal completion or a Python exception,
`outcome.json` records the outcome and any traceback. On a timeout or stop, the
backend kills the candidate, cancels any outstanding arm motion and waits for
confirmation. A gripper call still running is stopped at the measured opening.
A grasp whose call has returned is kept, also when the interrupted call had not moved
the jaw yet. Every exit restores this run's
obstacle exclusions, including for exported skills. Setup or cleanup failures
raise an error and leave the trial pending. A timeout after startup returns a
timed-out outcome to the caller.

## One trial

The session calls `ArmEvaluator` once per pending trial.

1. `world.reset(seed)`, the seed fixed by split and index, so every candidate
   sees the same scenes; `world.snapshot()` before.
2. `episodes.command("start")` on the learning-stack recorder.
3. `run_program` with the timeout.
4. `world.snapshot()` after; `judge.verdict(before, after)`.
5. `save` on success, `discard` otherwise; the saved episode's index goes on
   the record, with the recorder's time at `start` as `start_ts`.
6. Return the score and evidence. The session checkpoints the measurement and calculates the final held-out mean.

Judges are pure functions of the two snapshots (`LiftJudge`: the body rose at
least 5 cm; `PlaceJudge`: the body ended inside a box; `PlaceAtJudge`: within
5 cm of where another body stood), or `OperatorJudge`, which asks the person
at the robot. A `Snapshot` is each tracked body's pose, which is what the
MuJoCo sim publishes for its tracked bodies. `NoEpisodes` stands in for the
recorder on a stack without one.

## The autoresearch module

`AutoresearchModule` ([`mujoco/modules/module.py`](/packages/app/python/dimos/autoresearch/mujoco/modules/module.py#L125)) puts a robot behind the loop. Its config
names the session directory, the task, the budget and the judge; `start()`
creates the session and homes the arm. The scene settings have no default:
the robot's blueprint names `judge_body` (the object each reset places and
the judge scores), `place_body` (the place judge's target) and
`placement_bounds` (where the object may start), and a blueprint without
them fails at build. The coding agent's tools are its skills,
served over MCP: `task`, `scene`, `submit`, `run`, `stop_run`, `results`,
`leaderboard`, `freeze` and `note`. `run` and `freeze` run the trials on a
background thread and return at once; `results` is polled. The world is
`MujocoWorld` ([`mujoco/world.py`](/packages/app/python/dimos/autoresearch/mujoco/world.py#L83)): a seeded reset places `judge_body` through
`SimSceneSpec`, drives the arm home through the controller's trajectory task
(no plan, so it works from any pose), waits for it to hold still and for an
obstacle map of the new scene, then puts back whatever the last program
cleared from that map and waits for fresh poses; a snapshot stops the arm and
waits for it to hold still. Programs run on `LIVE_BACKEND`. `TruthSceneModule` ([`mujoco/modules/truth_scene.py`](/packages/app/python/dimos/autoresearch/mujoco/modules/truth_scene.py#L41)) answers `scan` from the
simulator's true poses so no detector is needed. The autoresearch module publishes an
`AutoresearchStatus` document ([`mujoco/status.py`](/packages/app/python/dimos/autoresearch/mujoco/status.py#L30)) on `autoresearch_status`, and
`session.json` goes idle, running, frozen, scored with the held-out rate.
The blueprint is `autoresearch-metal-sim`.

If the stack dies, restart it with `dimos run autoresearch-metal-sim --autoresearchmodule.session-dir <session-dir>`.
Keep the same task, judge, scene, placement bounds and program timeout. If the saved session
lacks `placement_bounds` or `program_timeout_s`, use a new session directory.

If an attempt was interrupted, first verify the stop and reset, then [record the recovery](/packages/app/docs/usage/autoresearch/candidate-contracts.md).
On resume, `run` or `freeze` keeps completed trials and continues at the first unfinished one
with the saved budget. The new stack records into a new folder, so episode numbers start at 0 again there.

## Run the coding agent from the autoresearch module

`start_actor(model=None, provider=None)` is an RPC on the autoresearch module, not a skill, so
the coding agent never sees it: it runs the coding agent on a thread of the autoresearch module
itself, and a Desktop app button can run a whole session with no terminal.
The agent is Pi (`dimos.evals.agents.pi`) with the prompt in [`mujoco/prompt.py`](/packages/app/python/dimos/autoresearch/mujoco/prompt.py),
pointed at this stack's MCP server, on the config's `model` and
`actor_provider` unless the call names others; `actor_max_steps` and
`actor_timeout_s` bound the run. The provider's key must be in the autoresearch module's
environment: put it in the `.env` of the dimos directory, which `dimos run`
loads. `anthropic` reads `ANTHROPIC_API_KEY`, `openai` reads
`OPENAI_API_KEY`, `google` reads `GEMINI_API_KEY`. Pi gets the module's skills as its own
tools, plus `read`, `grep`, `ls` and `wait`. It has no shell and cannot write files, so it
cannot move the arm outside a trial. Without the key or without `pi` on PATH, the coding
agent fails at once and the status says why.
`stop_actor()` kills the Pi process; the session stays as it is, so a
trial loop the coding agent started runs on. In the status document `actor` goes
idle, running, then done (the coding agent returned; freeze from the app if it did
not) or failed with `actor_error`, beside `actor_model` and `actor_provider`.
The trajectory (`trajectory.json`, the ATIF document), Pi's raw requests, its
system prompt and its stderr land under `<session>/actor/`.

## Export a skill

A frozen candidate can leave the autoresearch module as an Agent Skill folder in the
[agentskills.io](https://agentskills.io) format ([`mujoco/skill.py`](/packages/app/python/dimos/autoresearch/mujoco/skill.py)):

```
<name>/               the name is a slug of the task unless --name is given
  SKILL.md            what it does, how to run it, the score, known failures
  scripts/program.py  the frozen candidate, byte for byte
  scripts/run.py      runs it once on the running stack through
                      dimos.manipulation.code_policy.runner, printing the
                      outcome and trace path
  references/         api.md (the program API), hypothesis.md, and
                      findings.md from library/ if any
  assets/             validation.json (tallies, every held-out trial, model,
                      commit, blueprint, scene source) and up to four keyframes
```

Run `dimos autoresearch export <session-dir>` to export a skill offline. Use
`--name` to set the skill name and `--root` to select the destination directory.
On a running autoresearch module the `export_skill(name=None, force=False)` RPC does the same. Both refuse before a
candidate is frozen, and while it has no held-out score or a held-out pass
rate of 0, saying the score; `--force` (`force=True`) exports it anyway, and
SKILL.md states the score. The default root is
`~/.local/share/dimos/agent/skills` (`$XDG_DATA_HOME/dimos/agent/skills` when set).
The running gateway picks up the exported skill for the next model call and for
`/skill:` completion in open conversations. SKILL.md's metadata names the program API version as
`code-policy-api`. An agent reads SKILL.md, checks a matching stack is up,
then runs `python scripts/run.py` with the dimOS environment's Python. The script refuses a
stack whose blueprint is not the validated one, unless `--blueprint` names it. Any
program runs the same way with
`python -m dimos.manipulation.code_policy.runner <program.py> --task "..."`. Sessions from
before these fields existed export the blueprint, success rule, commit and
scene source as `unknown`.
