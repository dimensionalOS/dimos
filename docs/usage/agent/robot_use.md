# Robot use: an agent that drives robot arms by writing Python

This page explains the robot-use stack: an agent driving robot arms through Python cells, for a reader who knows dimOS modules,
blueprints, RPC and the agent harness.

In one sentence: the [agent harness](/docs/usage/agent/harness.md) drives two ARX X5 arms by writing Python cells that
call a robot API. Every part of that, from the cell sandbox to the motion guards, is a dimOS module, a module option or
a blueprint. None of the generic parts names the X5: another arm, or another number of arms, needs its own
connection, ManipulationModule config and robot-use config (see [The robot comes from
config](#the-robot-comes-from-config)).

The stack reaches the arms only through a connection module: the one module per robot (a `ConnectionModule`) that
wraps its driver, takes joint commands and publishes joint readings. A real X5 connection can therefore replace the
simulator's; above it, only the rig values (table, arm bases, cameras), which the X5 package takes from
RoboDojo's rig, would change if the real table differs. So far the stack has run on simulated arms and on a mock,
because dimOS has no real X5 driver yet. The simulated arms come from RoboDojo, a manipulation benchmark that simulates two X5 arms at a
table in Isaac Sim, sets each task and scores it; dimOS connects to it as the arms' driver. [Known issues and
limits](#known-issues-and-limits) lists what a real robot would exercise for the first time.

How to read it:

- [The system at a glance](#the-system-at-a-glance) and [One cell, end to end](#one-cell-end-to-end) give the whole
  picture in two screens.
- [What was added, layer by layer](#what-was-added-layer-by-layer) is the reference. Each part says what it is, where
  it lives, how you turn it on, and whether it changes anything for existing users.
- [Changes existing users can notice](#changes-existing-users-can-notice) lists every default-behaviour change in one
  place.
- [Known issues and limits](#known-issues-and-limits) lists what is not finished.

## The system at a glance

```
 dimos agent gateway (Node)           conversation with the robot-use profile: its SKILL.md
   Gemini on Vertex                   as loaded profile context, only the python tool
      │ MCP tools/call: python(code), python_wait(cell)
      ▼
 McpServer ──▶ CellsModule ──▶ sandbox process (one per conversation, variables persist)
                                 cell code:  robot.locate("red block"); robot.goto("left", xyz)
                                   │ typed RPC, one @rpc per robot API method (CBOR)
                                   ▼
                RobotUseModule ───────────────▶ Sam3Segmentation (SAM 3, isolated uv env)
                 the robot API      ───────────▶ X5Localize (object memory, planner boxes)
                 per-episode state    ◀── tf ── poses of cameras, grasp points, arm links
                   │ move_to_pose / move_to_joints / hold / set_gripper_position
                   ▼
                ManipulationModule  RoboPlan + multi-start IK; publishes all arm links on tf
                   │ execute(plan, guards)
                   ▼
                ControlCoordinator  JointTrajectoryTask with stop guards; settling gripper tasks
                   │ position_command          ▲ joint_state, 3 cameras + CameraInfo, task
                   ▼                           │
                RoboDojoConnection  serves RoboDojo's policy websocket ⇄ Isaac Sim
```

The whole stack is one blueprint, `arx-x5-robodojo-harness`. It is defined in
[harness.py](/dimos/robot/manipulators/arx_x5/blueprints/harness.py):

```python
arx_x5_robodojo_harness = autoconnect(
    robodojo_stack(),            # connection, coordinator, ManipulationModule, SAM 3, X5Localize, X5RobotUseModule
    McpServer.blueprint(),
    HarnessRuntime.blueprint(),
    CellsModule.blueprint(setup="dimos.agents.robot_use.client:cell_setup"),
)
```

Three kinds of process run:

1. **The dimOS system.** It runs the blueprint above, with each module in a forkserver worker. SAM 3 runs in its own
   isolated Python environment.
2. **The agent gateway.** This is the Node process behind `dimos agent`. It runs the conversation and reaches the
   system through McpServer.
3. **One sandbox child process per conversation.** CellsModule starts it, and it runs the model's Python.

## One cell, end to end

Suppose the model calls `python` with this cell:

```python
blocks = robot.locate("red block")
move = robot.goto("left", blocks[0].center, pitch=90)
print(move.ok, move.stop)
```

1. **Harness to cells.** The harness's `python` tool sends `tools/call python(code)` to McpServer, tagged with the
   conversation's id. CellsModule runs the cell in that conversation's sandbox.
2. **Cell to robot API.** `robot` is a proxy. `robot.locate(...)` calls `RobotUseModule.locate` over dimOS RPC and
   gets back `Thing` dataclasses, which CBOR carries natively.
3. **Perception.** `locate` takes the latest pictures from the three cameras and runs SAM 3 on each one for
   "red block". It drops outlines that are mostly the robot's own arm, matches the outlines across cameras, and
   measures each object as a visual hull above the table. The objects are remembered in `X5Localize`, which also adds
   them to the planner as boxes.
4. **Motion.** `robot.goto` turns the arm-friendly arguments (pitch, jaw, heading) into target poses and plans
   them with `ManipulationModule.move_to_pose(execute=False)`. ManipulationModule plans with RoboPlan and multi-start
   IK around the table, the other arm and the known objects, and prices the move and the way home after it. The robot
   API refuses before moving if they would overrun the step budget; otherwise `execute_move(plan_id, guarded=True)`
   runs the plan on the coordinator's `JointTrajectoryTask` with stop guards.
5. **Execution.** The coordinator ticks in lockstep with the simulator: each simulator reading is spent by the first
   tick that commands something, and the simulator steps only then. A guard ends the move as `reached`, `stalled`, `short`, `contact` or
   `watch`. The task reports how it stopped (`get_guard_stop()`), ManipulationModule measures where the
   arm ended, and both come back in `MoveResult`.
6. **Result.** The robot API converts the `MoveResult` into a `Move`, with its stop reason and the error in mm and
   degrees, or raises a `RobotError` such as `Blocked`. The cell prints `True reached`.
7. **Reply.** After the cell, `cell_setup`'s `after_cell` hook fetches the pictures that robot calls queued (for
   example from `robot.look()`) and the step count. The reply goes back to the model as one MCP result: JSON text plus
   image blocks.

## One episode, end to end

[run_harness_episode.py](/experimental/robodojo/run_harness_episode.py) runs one episode at a time.

1. **Start-up.** It starts `dimos run arx-x5-robodojo-harness` and a gateway of its own. Each episode gets its own
   McpServer port, zenoh domain and gateway state, so several episodes run on one host.
2. **Task.** RoboDojo connects to `RoboDojoConnection`'s websocket and resets the scene. The connection publishes a
   `RobotTask` (instruction, step limit, log folder, episode number). `RobotUseModule` starts a fresh `Episode` for it.
3. **Opening.** The launcher creates a conversation with `dimos agent run --profile robot-use --image ...`. It sends the
   task card and one picture per camera.
4. **Cells.** The model writes cells until it replies without a tool call. The launcher answers the first such reply
   with "Continue. ..." and ends the episode on the next one.
5. **Other endings.**
   - The profile's reply limit (100), or the launcher's time limit.
   - The benchmark ending the trial: the launcher aborts the run with `dimos agent abort`.
   - A model that keeps failing.
6. **TaskDone.** The launcher publishes `TaskDone`. `RoboDojoConnection` then answers RoboDojo with an empty action,
   which makes RoboDojo run its final success check.

## What was added, layer by layer

Opt-in means nothing changes unless a blueprint or caller asks for it.

### 1. Agent harness (TypeScript, `dimos/agents/`)

#### Profiles

A profile is one of main's `SKILL.md` profiles, chosen when a conversation starts:
- `dimos agent run --profile robot-use`;
- `createConversation {profile}`;
- `conversations.start(..., profile)`.

A conversation keeps its profile; there is no way to change it later. Three optional frontmatter fields narrow
a profile's conversations:
- `tools`: exactly the tools offered;
- `withoutExtensions`: the harness extensions it goes without;
- `contextPolicy`: how its context is kept.

Code: [harness/profiles/context.ts](/dimos/agents/harness/profiles/context.ts),
[shared/protocol/profiles.ts](/dimos/agents/shared/protocol/profiles.ts).
Docs: [harness.md](/docs/usage/agent/harness.md#profile-limits-and-the-python-tool).

| | General (default) | `robot-use` |
|---|---|---|
| Instructions | The dimOS agent prompt | [profile/SKILL.md](/dimos/agents/robot_use/profile/SKILL.md) (no robot in it) as loaded profile context, frozen when the conversation starts; the robot's description opens the conversation |
| Extensions removed | None | `dimos-prompt` and `dimos-runtime`: no dimOS prompt or runtime facts |
| Skills listed | The catalog | None: listing skills needs `read`, which the profile does not offer |
| Tools | All | Only `python` |
| Context policy | None | Pictures: once there are more than 20, drop the oldest until 14 remain. Replies: end the run at 100. |

A profile without these fields behaves as before the branch.

#### Context policy

The policy is stored per conversation and applied by an extension that is always installed and does nothing without
a policy. Code: [harness/context/policy.ts](/dimos/agents/harness/context/policy.ts).

- **Picture eviction.** This rewrites the request sent to the model, never the stored history.
  - At the end of each round of tool results, if the live picture count is over the limit, the oldest pictures are
    dropped. A tool result's pictures go together.
  - A dropped picture leaves a note, `[older picture removed to save context]`. A tool result keeps its reply
    text, and a `[older pictures removed to save context]` line is appended to it.
  - Eviction works in batches and replays deterministically, so the prompt prefix stays stable between batches and
    the provider's cache breaks only once per batch.
- **Reply limit.** After a tool round, if the conversation holds `maxReplies` or more model replies, the run ends
  without another model call.

#### The `python` tool

When McpServer lists both `python` and `python_wait`, the harness offers the model one tool, `python`. It calls
CellsModule's `python`. If the cell is still running after 50 s, the tool keeps calling `python_wait(cell)` itself,
so the model sees one call and one result per cell. If dimOS goes away mid-wait, it retries for 5 minutes, then
reports that the cell may still be running. If dimOS cannot be reached for the first call, the result is the
standard "not reachable" one that every dimOS tool gives. Code: [harness/tools/lib/cells.ts](/dimos/agents/harness/tools/lib/cells.ts).

#### CLI

- `dimos agent run --profile NAME` (already on `main`): new conversations only; NAME is a saved profile's id or name.
- `dimos agent run --image FILE`: repeatable; any image sharp reads, resized like the model's other images
  (`modelImage`), sent with the input. Before this change, `dimos agent run` sent no images
  (the TUI's `/image` command already could).
- `dimos agent abort --conversation ID`: stops a conversation's live run and withdraws its queued inputs.

Docs: [cli.md](/docs/usage/agent/cli.md), [gateway.md](/docs/usage/agent/gateway.md),
[harness.md](/docs/usage/agent/harness.md#profile-limits-and-the-python-tool).

### 2. Python cells: `CellsModule` (`dimos/agents/cells/`)

CellsModule is a generic module: any blueprint with McpServer can add it, and it knows nothing about robots.
Code: [cells_module.py](/dimos/agents/cells/cells_module.py), [sandbox.py](/dimos/agents/cells/sandbox.py).
Docs: [runtime.md](/docs/usage/agent/runtime.md#python-cells-cellsmodule).

- **Tools.** It serves two `@skill`s over MCP:
  - `python(code)` runs a cell.
  - `python_wait(cell)` waits for a cell that is still running.
- **Reply.** JSON `{output, error?, pictures?, status}` plus one MCP image block per picture.
  - `output` holds what the cell printed and the value of its last expression.
  - `error` holds the last frames of the traceback, plus the error's `details`.
- **Sessions.** Each conversation gets its own sandbox process; the MCP call's `_meta` names the conversation.
  - Variables persist from cell to cell, and cells run one at a time.
  - Past `max_sessions` (4) sandboxes, the least recently used idle one is closed. Busy ones are never closed, so the
    count can exceed 4.
- **Sandbox.** A spawned child process that adopts the host's transport and zenoh domain, so `app = Dimos.connect()`
  inside it finds the running system.
  - Limits: memory (`memory_bytes`, 16 GiB), threads (4) and output size.
  - A cell that runs past `cell_timeout_s` (900 s), or a crash, restarts the sandbox. The reply says the namespace was
    reset.
- **Hooks.** `setup="pkg.mod:function"` runs once in the sandbox before the first cell. It can fill the namespace and
  register `after_cell` hooks, whose dicts go into each reply's `status`.
- **`show(image, label=None)`** adds a picture to the reply; unlabelled pictures are numbered.
- **Logs.** With `log_dir` set, each conversation writes `cells.jsonl` and its pictures.

Before this branch, the agent could only run one-off processes through `bash`, or deploy long-running agent modules.
CellsModule adds a Jupyter-like kernel per conversation.

### 3. MCP: images as standard image blocks

`McpServer` now converts a skill's image output (data-URL `image_url` blocks) into standard MCP `image` blocks.
`image_url_block` converts them back for the LangGraph `Agent` (`agent.py`), so that agent behaves as before.
Code: [mcp_server.py](/dimos/agents/mcp/mcp_server.py), [content.py](/dimos/agents/mcp/content.py).

### 4. The robot API: `RobotUseModule` (`dimos/agents/robot_use/`)

The API the agent calls from its cells. [profile/SKILL.md](/dimos/agents/robot_use/profile/SKILL.md) documents it for the model;
it names no robot. The model reads the API only there, not from the methods' signatures as it would for a skill, so
[test_profile.py](/dimos/agents/robot_use/test_profile.py) checks that the manual documents every method in
`types.PUBLIC_METHODS` and that each documented call lists the method's parameters, kinds and defaults.

#### The robot comes from config

Nothing in `dimos/agents/robot_use/` is specific to a robot. `RobotUseConfig` says which robot it works:

| Field | What it is |
|---|---|
| `arms` | Each arm by the name the agent uses (`left`, say): a `RobotUseArm` with its ManipulationModule `planning_group`, its grasp point's `tip_frame`, its `base_frame`, and which tip-frame axes point out of the gripper and across the jaws (`approach_axis`, `jaw_axis`; dimOS grasps use z and y) |
| `description` | The robot as the agent needs to know it: world frame, table, arms and reach, gripper span, cameras, step rate. `RobotUseClient.opening` puts it first in the conversation's opening message, under "# This robot" |
| `camera_aliases`, `overview_camera` | Short camera names for the agent, and the camera that overlooks the table (the default for `image`, `camera` and `to_pixel`, and the one `locate` matches the others to first) |
| `table_z`, `self_mask` | The table top's height; the links whose pixels are blind (none by default) |
| `robot`, `step_s`, `step_origin`, `clock_start_s` | Which joint readings count, and how readings map to steps (`step_origin="first"` counts from the first reading; RoboDojo's stack sets `zero` with step 0 at 1 s) |
| `cameras` | The cameras a motion waits for; None, the default, waits for every camera |

A robot's cameras are inputs, so a robot with cameras subclasses the module to declare them: every
`<camera>_image` input with a `<camera>_camera_info` input is a camera. That is the dimOS pattern for per-robot ports
(`Recorder` does the same). `X5RobotUseModule` in [robot_use.py](/dimos/robot/manipulators/arx_x5/robot_use.py)
declares the X5 rig's three cameras and sets the config's defaults; its description is
[robot_use.md](/dimos/robot/manipulators/arx_x5/robot_use.md). A robot without cameras can use `RobotUseModule` with
config alone.

The cell finds the module by its RPCs (`RobotUseSpec`: `description`, `pictures`, `status`), not by its class name,
so a subclass is found too.

#### Methods

Each is one `@rpc` on [RobotUseModule](/dimos/agents/robot_use/robot_use_module.py):

| Group | Methods |
|---|---|
| Task and state | `task()`, `state()` (per arm: grasp point, joints, gripper, holding; `state.arms` or `state.<arm>`), `wait(steps)` |
| Pictures | `look(cams, marks=, masks=, grid=, crop=)`, `image(cam)`, `show(array, label)` |
| Perception | `find(text, cams)` (SAM 3 outlines), `measure(masks, height=)` (one object from outlines), `locate(text, cams, height=)` (find, match, measure; a single view's height from the camera's depth, the agent's `height=` or a guess, by `height_policy`) |
| Camera geometry | `camera(cam)`, `to_world(cam, uv, z=)`, `to_pixel(xyz, cam)`, `camera_models()` |
| Motion | `check(arm, xyz, ...)` (plan without moving), `goto(arm, xyz, by=, jaw=, pitch=, heading=, path=, gentle=, contact=, push=, final=)`, `gripper(arm, opening)`, `home(arm="all")` |
| For the launcher and `cell_setup` | `pictures()`, `status()`, `description()`, `event(kind, data)` |

#### Results and errors

Results are dataclasses in [types.py](/dimos/agents/robot_use/types.py):
- `Thing`, `Mask` and `Spot` (perception);
- `Move` and `Grip` (motion), and `DryRunResult` (`check`);
- `State`, `ArmState`, `Snapshot` and `CameraInfo`.

Errors are `RobotError` subclasses: `NotExecuted`, `Blocked`, `Dropped` and `NotFound`. `details` travels in the
exception's args, so the client rebuilds the same subclass, with its details, from the `RemoteError` that RPC
delivers.

#### `@robot_api`

Every API method is wrapped in this decorator. It:
1. checks the arguments against the signature;
2. waits for the current episode, or starts one in `standby` mode;
3. logs `robot_call` (its arguments, also by name) and `robot_result` (the `repr` and, as `value`, the result as
   plain JSON), or `robot_error` when the call fails, to the episode's `events.jsonl`;
4. refuses calls once the episode is over;
5. turns any other failure into a `RobotError`.

It uses `functools.wraps`, so the RPC proxy shows each method's real signature and docstring.

#### Per-episode state

The module is split in four: [robot_use_module.py](/dimos/agents/robot_use/robot_use_module.py) (the config, the
robot's clock, tasks and the RPCs), [episode.py](/dimos/agents/robot_use/episode.py) (one task's state),
[robot.py](/dimos/agents/robot_use/robot.py) (the arms' motions) and
[perception.py](/dimos/agents/robot_use/perception.py) (find, measure, locate and marked-up pictures).

`Episode` in [episode.py](/dimos/agents/robot_use/episode.py) is created for each `RobotTask`, so every episode starts
clean. It holds:
- the snapshots the agent's calls pinned, with their pictures (the module keeps the stream of snapshots itself);
- found outlines (`Found`: the agent's `Mask` and the localize `Outline`) and posed camera views;
- each camera's blind pixels, and the pictures queued for the agent's next turn;
- grasp targets and held objects.

#### How it uses other modules

It reaches them through Specs and streams:
- **Motion and arm state.** `ManipulationSpec`, wrapped by `RobotArms`, which holds one manipulation SDK `Arm` per
  arm (its state and joint presets). The SDK's `Arm` has no guarded, contact, push or dry-run moves and no settling
  gripper, so those go to `Arm.rpc` (ManipulationModule) directly: `move_to_pose(execute=False)`, `execute_move`,
  `clear_planned_path`, `move_to_joints`, `hold`, `set_gripper_position(settle=True)`, and `cancel` when an episode
  begins and ends. Calls that move wait for their answer as long as a motion may take
  (`motion_timeout_s`, through `with_rpc_timeout`), not the RPC client's default 120 s.
  - Each move is priced in control steps against the episode's limit, keeping `reserve_steps` (10) and any `push`
    steps for going home: the dry run gives the move's and the way home's durations, and a move over the budget is
    refused (`NotExecuted`) and its plan cleared. `final=True` turns the budget check off, and `home()` is never
    budget-checked.
  - A move that stops against something is `Blocked` unless the agent asked for `contact` (or `push`).
  - `state()` is `get_state`: joints, grasp points, gripper openings and whether each gripper holds something
    (`gripper_holding`, new on `PlanningGroupState`). ManipulationModule takes joint readings on its own stream and
    can be one reading behind, so `state()` asks again, for up to 2 s, until it has the robot API's latest reading.
- **Segmentation.** `PromptedSegmentationSpec` (SAM 3), through `Sam3Detector`, and the localize pieces
  (`detect_views`, `lift_views`, `measure_outlines`).
- **Object memory.** `SceneMemorySpec`, implemented by a `ManipulationLocalize` (`X5Localize` on the X5):
  `remember_objects`, `clear_object_at`, `object_box` and `forget`. What the API measures becomes planner boxes. A
  move's grasp target leaves the planner (`clear_object_at`, and ManipulationModule's `ignore_object` on a rig with a
  voxel map). When a gripper settles holding it, ManipulationModule's `hold_object(object_box(id), group)` carries it
  on that arm's tip and the memory forgets it; when the gripper lets go, `release_object(group)`.
- **Poses from tf.** The module keeps no kinematics. `TfCameras` reads camera poses, grasp points, arm bases and every
  arm link from tf at each snapshot's stamp.
- **Inputs.** It subscribes to `joint_state` (only for the readings' stamps, which count steps and time snapshots),
  each camera's image and `CameraInfo` (the subclass's inputs), `tf` and `robot_task`.

#### In the cell

[client.py](/dimos/agents/robot_use/client.py)'s `cell_setup` puts these names in the cell's namespace:
- `robot`: a proxy whose `robot.x(...)` is the `x` RPC;
- `np`, `math` and `cv2`;
- the error classes.

[geometry.py](/dimos/agents/robot_use/geometry.py) lets `to_pixel` and `to_world` run inside the cell, from camera
models fetched once. That avoids one RPC per point.

#### No `@skill`s of its own

MCP clients without cells drive the arms with dimOS's `ManipulationSkills` (`get_robot_state`, `move_to_pose`,
`move_to_joints`, `set_gripper`, `go_home`, ...), which `arx-x5-mock-mcp` includes. Each arm is a planning
group (on the X5, `left_arm` or `right_arm`).

Its methods run inside the `python` skill, which declares no capability, since most cells don't move. So the
methods that move (`types.MOVING_METHODS`: `goto`, `gripper`, `home`, `wait`) hold the movement capability
themselves while they run. McpServer serves its capability registry over RPC (`CapabilitySpec` in
[capabilities.py](/dimos/agents/capabilities.py): `acquire_capabilities`, `release_capabilities`), and
`RobotUseModule` holds `movement` as `robot.<method>`. A movement skill (`ManipulationSkills.move_to_pose` and the
rest, `@skill(uses=["movement"])`) then waits for a cell's move, up to 30 s, instead of driving the same arm at
once. The other way round, a cell's move waits for a movement skill and, if it is still busy, raises `NotExecuted`.
Without McpServer in the blueprint, nothing is held.

#### Messages

In [dimos/msgs/agent_msgs/](/dimos/msgs/agent_msgs/), so a robot connection needs nothing from the robot API:
- `RobotTask`: a connection publishes it to start an episode.
- `TaskDone`: the agent side publishes it to end one.

An episode logs to the task's `log_dir`, by default under `RobotUseConfig.log_dir` (`<log dir>/robot_use`).
`keep_measurements=True` also saves each measurement's inputs there (`measure/*.npz`). Each `find` logs a
`segmentation` event with every mask's outline in pixels, and saves the pictures it segmented under `pictures/`.

### 5. Motion: `ManipulationModule` and planning

Mostly opt-in through `ManipulationModuleConfig` or new RPC arguments; the defaults that changed are under
[Changes existing users can notice](#changes-existing-users-can-notice).

There is one way to plan a pose and one way to make a move:
- **Planning:** `plan_to_poses` and `plan_to_joints` plan from the measured state and leave the plan pending.
  `execute(plan_id=..., guards=...)` runs it.
- **One-call moves:** `move_to_pose` and `move_to_joints` are plan, then execute, then measure where the tip ended.
  `move_linear` is `move_to_pose` with a straight line. `ManipulationSkills`, `PickAndPlaceModule`, the Python SDK
  (`Arm.move_pose`, `move_joints`, `home`) and the robot API all call these, rather than chaining plan and execute
  themselves.

#### New RPCs on [ManipulationModule](/dimos/manipulation/manipulation_module.py)

- **`move_to_pose(poses, planning_group, path="auto", speed_scale, guarded, contact, push_ticks, execute,
  check_collision, blocking, timeout)`**
  - It plans with `plan_to_poses`, so `poses` can be several equivalent poses and the quickest plan wins.
  - `execute=False` only plans (a dry run), with the move's `duration` and the estimated way back to the "home"
    preset (`home_duration`), and leaves the plan pending: `execute_move(plan_id, ...)` runs it as the move would have
    run, and `clear_planned_path()` drops it. That is how `check` and the robot API's step budget work.
  - `blocking=False` returns once the motion is dispatched, without measuring its end.
- **`move_to_joints(joints, planning_group, speed_scale, guarded, execute, timeout)`**: any planning group by name,
  with or without a tip.
- **`hold(duration, planning_groups, timeout)`**: stand still for a time measured on the robot's clock. It watches for a drop if a gripper holds
  something.

#### Held objects

ManipulationModule keeps one held record per planning group, under a lock: whether its last settled close
stopped on an object and at what jaw width (`set_gripper_position(settle=True)`), and the boxes `hold_object` put
in for it. `gripper_holding` and `PickAndPlaceModule` read it.

- **`hold_object(box, planning_group=None)`** carries an `ObjectBox` (centre, size, optional `surface_top` and
  `yaw_deg`) on the group's tip as a planner box. With a voxel map it also rides on the tip out of the map and cuts
  its old place. `planning_group` names the arm when several have a gripper; the boxes are then
  `scene/held/<group>` and `scene/target/<group>`, otherwise `scene/held` and `scene/target`. Without a voxel map
  (an RGB rig), only the planner box is put in.
- **`release_object(planning_group=None)`** takes a group's boxes out and clears its record; without a group,
  every group's and the `ignore_object` cut.
- **A dropped object** (a guarded move stopped as `DROPPED`) clears the group's record and takes its boxes out.
- An open that settles holding nothing clears the width, but the boxes stay until `release_object`. An open that
  did not open (`problem`) keeps the record.

#### Changed RPCs

- **`plan_to_poses(targets, speed_scale, path="free", check_collision=True)`.**
  - Each group's target can be several equivalent poses (a symmetric gripper rolled half a turn, say); the quickest
    plan wins.
  - `path`: `free` (the default and the old behaviour) is IK and a collision-free joint path; `line` is a straight
    Cartesian line; `auto` tries a line first, then `free`.
  - It rejects a pose stamped in a frame other than the world. It used to treat any frame as the world.
- **`move_linear(dx, dy, dz, ...)`**: now `move_to_pose(path="line")` to the tip's pose moved by the offset.
- `execute(..., guards=)`.
- **`set_gripper_position(..., settle=True)`**: the one place a gripper command waits for the jaws to settle.
  `ManipulationSkills.set_gripper`, `open_gripper` and `close_gripper`, `PickAndPlaceModule` and the robot API use it.
  `ManipulationSkills.go_home` and the SDK's gripper calls still command without waiting.
  - It returns `settle` (a `GripperSettle`: where the jaws stopped, 0 closed to 1 open, and whether they stopped
    moving within the timeout) and `holding` (they settled on an object).
  - A task that tracks settling itself (the lockstep gripper task) says when. Otherwise the readback is polled until
    it stops changing; an open counts as arrived within `open_tolerance`, since jaws at the open stop halt short of
    1.0.
  - A gripper with no position readback is still commanded; the result then has no position.

#### `MoveResult`

New fields: `stop`, `path`, `end_pose`, `target`, `position_error`, `orientation_error`, `duration` and `home_duration`.
For a guarded move, `succeeded` means `stop` is one of `reached`, `completed` or `contact`; an unguarded move has no
`stop` and succeeds when its execution does.

How the stop is reported:
- `watch` while a gripper holds something is reported as `dropped`.
- `stalled` or `short` within `stop_short_tolerance` of the target counts as `reached`.

Types: [manipulation_spec.py](/dimos/manipulation/manipulation_spec.py).

#### Config

- `guards`: the `TrajectoryGuards` used by guarded moves.
- `cartesian_path`, `static_obstacles` (for example the table), `state_max_age` and `stop_short_tolerance`.
- `grasp_verification`: the grasp thresholds, moved here from `PickAndPlaceModuleConfig` and `RobotModelConfig`, plus
  the new `drop_share`.

#### tf for perception

These options let perception get poses from tf rather than computing kinematics itself:
- `tf_per_reading=True` publishes tf from every joint reading, stamped with the reading's time, instead of from a
  10 Hz thread. Each picture then has link poses at its own stamp.
- `tf_extra_links` (existing) lists extra links to publish. The X5 lists all 22 arm and finger links.
- `RobotModelConfig.tf_measured_joints` (new) poses links of joints the planning model doesn't have, such as gripper
  fingers, from their measured values. Without it, the fingers would be drawn closed whatever the gripper did.

#### Multi-start IK

[kinematics/config.py](/dimos/manipulation/planning/kinematics/config.py) and
[pink_ik.py](/dimos/manipulation/planning/kinematics/pink_ik.py).

- `kinematics=MultiStartKinematicsConfig(...)` (or `"multistart"`) is Pink IK with `least_travel=True`: instead of
  stopping at the first collision-free solution, it tries every restart and keeps the one with the least weighted
  joint travel from the current joints (`travel_weights`).
- The default is still Pink IK, stopping at its first solution.

#### Supporting changes

- [execution_manager.py](/dimos/manipulation/execution_manager.py) passes guards to each task.
- [grasp_verification.py](/dimos/manipulation/grasp_verification.py): `stopped_on_object` and `drop_floor`.
- [world_monitor.py](/dimos/manipulation/planning/monitor/world_monitor.py): a configurable maximum state age (the
  simulator waits arbitrarily long between steps).
- `StaticObstacle` in [spec/config.py](/dimos/manipulation/planning/spec/config.py).

### 6. Control: guards, lockstep clock, settling grippers

#### Trajectory stop guards

`TrajectoryGuards` in [trajectory_task.py](/dimos/control/tasks/trajectory_task/trajectory_task.py) are rules checked
every tick against the measured joints. Each is off unless set:

| Rule | Ends the trajectory when | Result |
|---|---|---|
| `reach_tolerance` | Every joint is within tolerance of the last point, after it was commanded | `reached` (success) |
| `stall_ticks` | The arm stops progressing while still behind its command, for N ticks | `stalled` |
| `settle_ticks` | The end has passed and the arm hasn't reached within N ticks | `short` |
| `contact_tolerance` | A joint lags its command by more than the tolerance for `contact_ticks` | `contact` |
| `watch` | A watched joint, such as a gripper finger, leaves its band, for example when the object drops | `watch` (fail) |
| `expect_contact` | Turns `contact`, `stalled` and `short` into success, reported as `contact` | for touching on purpose |
| `push_ticks` | After a success, keeps pressing on the final point for N ticks | for buttons and seating |

Guards are passed as an argument: `task_invoke(task, "execute", {..., "guards": ...})`. A guard stop sends no further
command, so the arm holds its last one.

`JointTrajectoryTask.get_guard_stop()` reports how the last guarded trajectory stopped, as a `GuardStop`:
- `reason`, the rule that stopped it;
- `succeeded`;
- `end_positions`, the trajectory's and the watched joints' readings at the stop;
- `tripped`, the watched joints out of their band.

`TrajectoryStatus` is unchanged. ManipulationModule passes the `GuardStop` on in `ExecutionResult.guard_stop`.

`sample_ahead=True` makes each tick command where the joints should be at the next reading. It is meant for lockstep.

#### Lockstep clock

`ControlCoordinatorConfig.clock="lockstep"`. Code: [tick_loop.py](/dimos/control/tick_loop.py),
[coordinator.py](/dimos/control/coordinator.py), [connection_source.py](/dimos/control/connection_source.py).

- **Each robot reading is spent by the first tick that commands,** stamped with the newest reading's time, with a
  fixed `dt` of `1/tick_rate`. Between readings and pokes the loop sleeps; it does not poll.
- **Commands are written only when a task outputs one.** When nothing is moving, nothing is written, and the simulator
  does not step. Thinking therefore costs no simulator steps, and each commanded tick is one step of the episode's
  limit.
- **A task command wakes the loop at once** (`poke`), and `task_invoke` fills `t_now` with the robot's time.
- **The wall clock stays the default** (`clock="wall"`).

#### Gripper settling

`settle_ticks` on the gripper task. Code: [gripper_task.py](/dimos/control/tasks/gripper_task/gripper_task.py).

- The task stops commanding once the jaws' readings agree for N readings. That covers open, closed, or stopped on an
  object.
- `settled()` reports it.
- `travel` sets the finger range that counts as 0..1.

### 7. Perception: RGB-only localization and the self-mask (`dimos/perception/localize/`)

#### RGB geometry

`PerceptionLocalizeConfig.geometry=RgbLocalizeConfig(support_z=...)` (new; `support_z` is the table height). It locates objects from
several RGB cameras with no depth sensor. Code: [rgb.py](/dimos/perception/localize/rgb.py),
[hull.py](/dimos/perception/localize/hull.py), [camera_view.py](/dimos/perception/camera_view.py).

The steps:

1. **Synced frames.** One picture per camera, within 20 ms of a common moment.
2. **Detect** (`detect_views`). The detector segments the text query in each picture; SAM 3 gives masks directly.
   Each mask becomes a `HullView`: the outline in its camera, posed by tf at the picture's stamp, with the robot's
   own pixels removed. Outlines that are more than half robot pixels are dropped.
3. **Lift** (`lift_views`). It runs the next two steps: match, then measure (`measure_outlines`).
4. **Match.** Outlines are grouped across cameras, at most one per camera, by the assignment with the least total gap
   between their centre rays. An outline whose centre ray passes more than 4 cm (`MATCH_GAP_M`) from a group's starts
   a new object.
5. **Measure.** Voxels above the table are carved: a voxel survives unless a camera that can judge it sees it outside
   the outline. A box or a round shape (cylinder, bowl, cup) is fitted to the result. The output is centre, size, yaw,
   top and bottom heights, shape, and warnings.
   - With a single view, height and depth are guesses, flagged `single_view` with a warning.

Supporting pieces:
- `PerceptionLocalize.locate_views` (a plain method) returns the objects as `Sighted`, and `@rpc locate_things` as
  dicts.
- `LocalizeCamera` and `cameras=[...]` let one localize module take several cameras.

#### Self-mask

Code: [self_mask.py](/dimos/perception/localize/self_mask.py).

- `LinkHulls.from_urdf(urdf, prefixes=["left_", "right_"])` keeps the convex hull of each link's visual mesh. It
  needs `trimesh` and `yourdfpy` (the `planning` extra), imported only there, so the localize module does not need
  them.
- `tf_mask(camera, tf, ts)` poses the hulls from tf at the picture's stamp and fills their outlines: these are the
  robot's own pixels, the "blind" pixels.
- Blind pixels cannot judge occlusion, so an arm in front of an object does not cut it.
- `SelfMaskConfig` turns it on in a localize module (`self_mask=`). The robot API uses the same helper.

#### Detector protocol

`MaskDetector` in [dandetect.py](/dimos/perception/localize/dandetect.py) is for detectors that return masks.
Registry entries `"sam3"` (detector and segmenter) and `"none"` (embedder) were added.

#### Object memory in `ManipulationLocalize`

Code: [manipulation_localize.py](/dimos/manipulation/manipulation_localize.py).

- `remember_objects(things, replace_labels)`: stores measured objects, replacing old ones that overlap and every old
  one with a label in `replace_labels` (`locate` passes its query; `measure` passes none).
- `object_obstacles=True` keeps one yawed planner box per remembered object.
- `clear_object_at(xyz)`: takes the grasp target, chosen by position, out of the planner until it is measured
  again; returns its id.
- `object_box(id)` gives a measured object its measured size, yaw and support (`surface_top`), for
  ManipulationModule's `ignore_object` and `hold_object` (see [Held objects](#held-objects)).

### 8. SAM 3 as an isolated module

SAM 3 needs transformers 5, and dimOS pins transformers below 4.54. So `Sam3Segmentation` is an
`IsolatedPythonModule` that runs in its own uv environment, [native/python/sam3](/native/python/sam3/), and is reached
over RPC.

- **RPC:** `segment(image, text, boxes=, threshold=)` returns masks with scores.
- **Spec:** `PromptedSegmentationSpec`, injected where a module declares it.
- **Weights:** its `model_path` config: `--sam3segmentation.model-path` on `dimos run`, or
  `SAM3SEGMENTATION__MODEL_PATH`. They are gated on Hugging Face.
- **Adapters:** `Sam3Detector` and `Sam3BoxSegmenter` make it a localize detector.
- **Tests:** `FakeSam3Segmentation` matches colours instead of running a model.

Code: [sam3.py](/dimos/models/segmentation/sam3.py), [sam3_detector.py](/dimos/models/segmentation/sam3_detector.py),
[fake_sam3.py](/dimos/models/segmentation/fake_sam3.py).

### 9. RPC and runtime fixes

- **RPC respects `--zenoh-domain`.** Before, every run on a host shared one RPC namespace: a second run refused to
  start, and parallel runs could answer each other's calls. `ZenohRPC.call_address(name)` gives the key under the
  run's prefix (`zenoh_prefix`, now in [zenohservice.py](/dimos/protocol/service/zenohservice.py)), and native
  modules are handed that key, so they serve in the domain too. With no domain set, nothing changes.
  Code: [zenohrpc.py](/dimos/protocol/rpc/zenohrpc.py).
- **A caller's `rpc_timeout` now also sets the zenoh query deadline.** Before, calls were cut off at the method's
  configured timeout (120 s by default), whatever the caller allowed. Code: [spec.py](/dimos/protocol/rpc/spec.py).
- **`with_rpc_timeout(method, seconds)`** makes one call of a module proxy's RPC wait as long as its caller asks
  (`RpcCall.with_timeout`); a plain method passes through. Code: [rpc_client.py](/dimos/core/rpc_client.py).
- **Isolated Python runtimes adopt the parent's GlobalConfig.** The RPC-domain change needs it: without it, under
  `--zenoh-domain` they would serve RPC in the default domain, and start-up would hang. Code: [bootstrap.py](/dimos/experimental/isolated_python/bootstrap.py).

### 10. The robot: ARX X5 (`dimos/robot/manipulators/arx_x5/`)

- **[config.py](/dimos/robot/manipulators/arx_x5/config.py):** the arm alone:
  - joint names, limits and speeds;
  - the finger mapping: joint7 is the finger, joint8 mimics it in the model, and a gripper opening of 0..1 moves
    joint7 over 54 mm (`opening_to_finger`, `finger_to_opening`);
  - one arm's model with its grasp point, fingertips and wrist camera (`x5_arm_model`), and the two-arm connection
    model and commands.

  The URDF is RoboDojo's own, so the model matches the simulator. The benchmark's table setup is RoboDojo's, in
  [rig.py](/dimos/simulation/robodojo/rig.py) (below).
- **[cameras.py](/dimos/robot/manipulators/arx_x5/cameras.py):** the three cameras as `CameraInfo` plus tf mounts. The
  head camera is fixed; each wrist camera hangs off its arm's `link6`. Names are in `X5_CAMERA_NAMES`.
- **[self_mask.py](/dimos/robot/manipulators/arx_x5/self_mask.py):** the 22 links to publish
  (`X5_SELF_MASK_LINKS`), the finger tf joints, and `x5_self_mask()`.
- **[robot_use.py](/dimos/robot/manipulators/arx_x5/robot_use.py):** `X5RobotUseModule`, the robot API with the
  rig's cameras, arms (`approach_axis="x"`: the X5's grasp point points along x), table and self-mask, and
  [robot_use.md](/dimos/robot/manipulators/arx_x5/robot_use.md), the rig's description for the agent.
- **[localize.py](/dimos/robot/manipulators/arx_x5/localize.py):** `X5Localize`, a `ManipulationLocalize` with three
  RGB cameras, SAM 3, the self-mask and `object_obstacles`.
- **[coordinator.py](/dimos/robot/manipulators/arx_x5/coordinator.py):** `X5Coordinator`, the ControlCoordinator
  with the X5 connection's streams.
- **[blueprints/basic.py](/dimos/robot/manipulators/arx_x5/blueprints/basic.py):**
  - `x5_coordinator(lockstep=)`: a trajectory task over both arms plus a settling gripper task per arm.
  - `x5_planner(lockstep=)`: ManipulationModule with multi-start IK, X5 guards (reach within about 4 mm, stall after 4
    steps, contact at a 0.3 rad lag) and the finger tf joints; with `lockstep=True`, also tf per reading.
- **[blueprints/agentic.py](/dimos/robot/manipulators/arx_x5/blueprints/agentic.py):**
  - `robodojo_stack()`: the rig without an agent.
  - `arx-x5-mock-mcp`: a mock X5 pair on the wall clock with McpServer, `ManipulationSkills` and
    `X5RobotUseModule(standby=True, cameras=[])`, for `dimos mcp call` (no agent).
- **[blueprints/harness.py](/dimos/robot/manipulators/arx_x5/blueprints/harness.py):** `arx-x5-robodojo-harness`.

Registered in `all_blueprints.py`:
- blueprints: `arx-x5-robodojo-harness` and `arx-x5-mock-mcp`;
- modules: `cells-module`, `robot-use-module`, `x5-robot-use-module`, `sam3-segmentation`, `x5-coordinator`,
  `x5-localize` and `robo-dojo-connection`.

### 11. The benchmark: RoboDojo (`dimos/simulation/robodojo/`)

- **[connection.py](/dimos/simulation/robodojo/connection.py):** `RoboDojoConnection`, a `ConnectionModule`. It *is*
  RoboDojo's policy server: RoboDojo's eval client connects to its websocket the way a robot talks to its driver.
  - Each observation becomes `joint_state`, three images with `CameraInfo`, and (at reset) a `RobotTask`.
  - Each `position_command` becomes the step's action.
  - With no command it answers "wait", and the simulator does not step: this is lockstep.
  - It writes the episode's `events.jsonl`.
  - The websocket server is XPolicyLab's, from RoboDojo's folder (`xpolicylab_root`), on the module's event loop,
    listening on `listen_host` by default. Episodes log under `log_root` (default `<log dir>/robodojo`).
- **[rig.py](/dimos/simulation/robodojo/rig.py):** the benchmark's table setup (`ROBODOJO_RIG`: table height
  0.765 m, arm bases at (±0.30, −0.45), the head camera's pose), its control step and clock, the table obstacles
  and the two-arm model in it (`robodojo_dual_x5_model_config`).
- **[observation.py](/dimos/simulation/robodojo/observation.py):** RoboDojo's observation format (task parsing, the
  wait sentinel).
- **[fake_connection.py](/dimos/simulation/robodojo/fake_connection.py) and
  [testing.py](/dimos/simulation/robodojo/testing.py):** a fake simulator for tests and the scripted demo.
  `RoboDojoKinematics` (Pinocchio FK) is its ground truth; nothing at run time uses it.

### 12. Benchmark tooling (`experimental/robodojo/`, not part of the library)

See its [README](/experimental/robodojo/README.md):
- `run_harness_episode.py`: the episode launcher described above.
- `policy/`: the XPolicyLab policy that runs inside RoboDojo's process. It imports no dimOS, and passes observations
  and actions through, adding the step count and step limit. `setup_eval_policy_server.sh` launches dimOS's side.
- `install_dimos_policy.sh`: installs the policy into a RoboDojo checkout.
- `models.json`: adds Gemini 4 Hydrogen and Neon to pi-ai's Vertex provider.
- `demo_scripted_episode.py`: a scripted pick through the whole stack on the fake simulator.

## Changes existing users can notice

Almost everything above is opt-in. These are the exceptions:

- **Result dataclasses have new fields, so mixed versions cannot exchange them over RPC.** The CBOR decoder refuses a
  payload without a field the class has. New: `MoveResult`'s `path`, `stop`, `end_pose` and the rest;
  `CommandResult`'s `settle`, `holding` and `problem`; `ExecutionResult.guard_stop`;
  `PlanningGroupState.gripper_holding`; and `ObjectBox.yaw_deg`.
- **`hold_object` no longer needs a voxel map.** Without the box filters it carries the planner box alone, where it
  used to refuse. With several gripper arms it takes a `planning_group` instead of refusing.
- **Under `--zenoh-domain`, RPC keys move under the domain** (`dimos-domains/<domain>/rpc/...`), so processes on this
  branch and on `main` in one domain cannot call each other. Isolated Python runtimes now take every GlobalConfig
  field from their parent, not only the domain. Without a domain, nothing changes.
- **MCP image output is now standard MCP `image` blocks**, not data-URL `image_url` blocks. External MCP clients see
  the change; dimOS's own `Agent` converts them back.
- **Joint positions up to 1e-9 past a limit** are clamped onto the limit instead of rejected
  ([joint_space.py](/dimos/manipulation/planning/spec/joint_space.py)).
- **ManipulationModule's tf thread** now also starts when only `static_transforms` is set, and statics are published
  as copies.
- **The wall-clock tick loop** now gives the first tick `dt=0`.
- **A blueprint that adds CellsModule** offers `python` to `dimos`-profile conversations too, since their tools are
  unrestricted.
- **`plan_to_poses` rejects poses stamped in another frame.** Before, it planned to their coordinates as if they were
  in the world frame. Its failure message now lists each path it tried, for example `Planning failed: free: IK
  failed: ...`. Everything that now moves through `move_to_pose` and `move_to_joints` sees the same: the
  `ManipulationSkills` moves (`move_to_pose`, `move_to_joints`, `go_home`, `go_init`), the SDK's `move_pose`,
  `move_joints` and `home`, and `PickAndPlaceModule`'s moves.
- **`move_linear` scales the tip's speed limit by `speed_scale` too**, as `move_to_pose` lines do. With the default
  `speed_scale`, the configured `linear_speed_scale` (0.5), the tip's speed limit is half what it was. Its
  `MoveResult` now also carries the measured end pose and errors.
- **`ManipulationSkills.set_gripper`, `open_gripper` and `close_gripper` wait for the gripper to settle** and report
  where it stopped and whether it holds an object.
- **`PickAndPlaceModule` settles and judges its gripper through `set_gripper_position(settle=True)`.**
  ManipulationModule's `grasp_verification` now decides both when the jaws have settled and whether a close is a
  grasp or an open is open.
- **`grasp_verification` moved to `ManipulationModuleConfig`.** It is gone from `PickAndPlaceModuleConfig` and
  `RobotModelConfig`, so code that sets it there must set it on ManipulationModule instead.
- **`ManipulationModule.generate_cartesian_plan` is gone.** The Viser operator now uses
  `generate_plan_to_pose_targets`, so its Cartesian plans go through the same line-path planner and speed scaling as
  other line plans.

## Generic versus X5 or RoboDojo-specific

**Generic, and usable by any robot:**
- CellsModule; profiles and the context policy;
- the robot API (`dimos/agents/robot_use/`) and its manual: a robot supplies its arms, cameras, table, self-mask and
  description through `RobotUseConfig` and, for cameras, a subclass;
- trajectory guards, the lockstep clock and gripper settling;
- `move_to_pose`/`move_to_joints`/`hold`, multi-start IK, `tf_per_reading` and `tf_measured_joints`;
- the RGB localize path and the self-mask; the SAM 3 module;
- the RPC fixes.

**Specific to the X5 or RoboDojo, by design:** everything under `arx_x5/` and `simulation/robodojo/`, and the
benchmark tooling. The X5 package takes its rig (table height, arm bases, camera model, table obstacles) from
`simulation/robodojo/rig.py`, so a real X5 at another table needs its own rig values.

**Still to generalize:**
- The robot API counts in control steps (`wait(steps)`, the step budget). On a robot without a stepped simulator they
  are ticks of the control loop; a time-based form would read more naturally.
- The robot API's grasp frame assumes a parallel gripper that approaches along one axis.

## Running and checking it

Without the simulator:

```bash
uv run python experimental/robodojo/demo_scripted_episode.py
```

The demo runs a scripted pick through the full stack on the fake simulator, and should end with lines like
`steps used: 51 of 1200 (wait answers: 0)` and `episode status: done: picked it`.

```bash
uv run pytest dimos/agents/robot_use dimos/agents/cells dimos/perception/localize dimos/manipulation dimos/control
```

The TypeScript test `harness/robot_use/robot_use.test.ts` runs with `npm test` in `dimos/agents`.

With a mock arm (no cameras, no agent):

```bash
dimos run arx-x5-mock-mcp
```

```bash
dimos mcp call move_to_pose --arg x=-0.2 --arg y=-0.1 --arg z=0.9 --arg planning_group=left_arm
```

With RoboDojo: see [experimental/robodojo/README.md](/experimental/robodojo/README.md) for the setup.

## Watching a run: the live view

`LiveViewModule` ([dimos/agents/robot_use/live_view/](/dimos/agents/robot_use/live_view/)) serves a page that shows
a run as it happens; it only reads, and sends nothing to the robot or the agent. On one screen:

- **Agent:** each conversation's turns as they stream: the model's thinking, its text, each tool call's code and the
  result under it, and a running tool's output.
- **Cameras:** every camera, with the latest `find`'s mask outlines, the grasp point projected through each camera's
  lens, and the last `goto` or `check` targets and measured objects.
- **Arm:** the arm in 3-D from its joint readings, the commanded arm as a ghost while it moves, the grasp point's
  trail, the camera frustums, and measured objects as boxes.
- **Measurements:** the grasp point in the world, the tracking error (commanded to measured grasp point), the last
  move's error with a bar per recent move, each joint (measured, commanded, error, effort, the last 30 s), each
  `find`'s pictures with their outlines, and every robot API call with its arguments, result and time.

It follows three sources: its streams (`<camera>_image` and `<camera>_camera_info` for the cameras a subclass
declares, `coordinator_joint_state`, `coordinator_joint_command`, `tf`), the newest episode's `events.jsonl` under
`episodes_dir`, and the agent gateway. For the gateway it runs
[frontends/watch/watch.ts](/dimos/agents/frontends/watch/watch.ts) with Node (24 or newer), which attaches to the
newest and every running conversation as a viewer and prints what happens as JSON lines.

`openyam-harness` includes `OpenYamLiveView` at `http://127.0.0.1:7790/`. To watch a harness started without it,
run it alone beside the harness; it shares the transport and does not claim the coordinator's name:

```bash skip
python -m dimos.robot.manipulators.openyam.blueprints.live_view
```

A robot of another kind gets one by subclassing `LiveViewModule` with its camera inputs and setting `model`,
`base_xyz` and `tip_frame` (see [openyam/live_view.py](/dimos/robot/manipulators/openyam/live_view.py)).

## Known issues and limits

- **Pose lookups need fresh tf.** ManipulationModule publishes tf at every simulator reading (`tf_per_reading`, on
  with `lockstep=True`). A real robot needs the same, or lookups wait up to `tf_wait_s` and then fail.
- **There is no real X5 driver in dimOS.** The mock blueprint stands in, and has McpServer but not the harness.
- **Nothing has run on real hardware yet.** A real robot would exercise for the first time:
  - tf published at every joint reading;
  - guard tolerances tuned in simulation (contact at a 0.3 rad lag, reach within about 4 mm);
  - real camera calibration and latency;
  - wall-clock timing.
- **Some of the robot API assumes a stepped simulator.** `wait(steps)` and the step budget count control steps; on a
  real robot they would need a time-based meaning.
- **The coordinator's `execute_trajectory` RPC takes no guards.** Guards reach the task only through `task_invoke`,
  which ManipulationModule uses.
- **Obstacles come only from what the robot API measured.** Nothing watches the scene live.
- **Nothing on the branch is committed.** `experimental/robodojo/reference/`, `fixtures/` and `native_results/` must
  stay out of commits.
