# RoboDojo

[RoboDojo](https://robodojo-benchmark.com/) is a manipulation benchmark for two ARX X5 arms
in Isaac Sim: 42 simulation tasks in five capability dimensions, 54 runnable with the random
layouts of the generalization tasks. RoboDojo scores every episode itself.

This folder lets the dimos agent and manipulation stack drive RoboDojo's robot. The suite
`dimos.evals.suites.robodojo` has one eval case for each of the 54 tasks.

## Status

Run against RoboDojo (a2bf7a7) in its Docker image on one L4, on `stack_bowls`:

- The launch through `scripts/robodojo.sh eval`, the bridge, depth and the camera matrices.
- The arm model: the grasp frames it predicts land on the grippers in Isaac's image, for
  both arms. The camera frame is USD's (the camera looks down -z, y up).
- Isaac runs about 4 times slower than the wall clock.
- One full case with an agent: RoboDojo scored it 0.15 (two of three bowls stacked) at
  the 800-step limit.

Not checked: the other 53 tasks, the gripper's travel in steps, the wrist cameras.

## How it works

dimos does not run Isaac Sim. RoboDojo runs the scene, the robot, the physics and the
scoring, in its own Python. dimos connects to it as a policy, through
[XPolicyLab](https://github.com/XPolicyLab/XPolicyLab), the way every policy on RoboDojo's
leaderboard does.

```
 RoboDojo's Python (Isaac Sim 5.1, Python 3.11)        dimos
 ┌───────────────────────────────────────┐            ┌─────────────────────────────────┐
 │ RoboDojo eval client                  │   state    │ RoboDojoConnection              │
 │   scene, robot, physics, scoring      │ ─────────> │   joint state to the coordinator│
 │                                       │   camera   │ RoboDojoSimModule               │
 │ XPolicyLab/policy/dimos_agent         │ ─────────> │   color, depth, camera_info, tf │
 │   deploy.py -> bridge.py (DimosBridge)│    cmd     │                                 │
 │                                       │ <───────── │ coordinator, manipulation,      │
 └───────────────────────────────────────┘   zenoh    │ localize, grasps, agent         │
                                                      └─────────────────────────────────┘
```

| File | Runs in | What it does |
|---|---|---|
| `runner/dimos_agent/deploy.py` | RoboDojo | The policy's entry point: RoboDojo's eval client calls it once per episode. |
| `runner/dimos_agent/bridge.py` | RoboDojo | Sends each observation out and steps RoboDojo with the targets dimos last sent. It imports nothing from dimos or RoboDojo. |
| `runner/dimos_agent/model.py` | RoboDojo | The policy server RoboDojo's harness starts. It gives no actions. |
| `install.py` | dimos | Puts the policy and a depth env_cfg in a RoboDojo checkout. |
| `docker_launcher.sh` | dimos | Runs RoboDojo's eval command in its Docker image (`ROBODOJO_LAUNCHER`). |
| `protocol.py` | dimos | The message format and the zenoh session. |
| `robodojo_connection.py` | dimos | Both arms and grippers as a `ConnectionModule`, for the coordinator. |
| `robodojo_sim_module.py` | dimos | The head camera as a dimos depth camera. |

### What is added to RoboDojo's checkout

`install.py` adds files and changes none of RoboDojo's:

- `XPolicyLab/policy/dimos_agent/`: the policy, with the three launch scripts copied from
  RoboDojo's own `demo_policy`.
- `env_cfg/dimos_arx_x5.yml` and `env_cfg/camera/dimos_camera.yml`: RoboDojo's `arx_x5`
  setup with depth and the camera matrices on for the head camera. `config_name` stays
  `arx_x5`, so the scene layouts and the result path are RoboDojo's.

### Messages

msgpack over zenoh, on one TCP endpoint (default `tcp/127.0.0.1:7449`), under the key
prefix `robodojo/`:

| Key | Direction | Content |
|---|---|---|
| `state` | RoboDojo to dimos | Step, sim time, each arm's 6 joints, each gripper as last told (0 closed to 1 open). One for each control step, and every 0.2 s while RoboDojo waits. |
| `camera` | RoboDojo to dimos | One RGB-D frame of the head camera, its intrinsics and its pose in the world. |
| `status` | RoboDojo to dimos | Episode start, with RoboDojo's instruction for it, and episode end. |
| `cmd` | dimos to RoboDojo | A target for both arms' joints and both grippers, or "release" when dimos is done. |

The bridge never sends the task's score, the object poses or the task name.

### The task text

The agent's task is RoboDojo's own text for the episode: the instruction, and the official
description with its public scoring. RoboDojo gives both to every policy in each
observation. The eval writes them to the agent's `task` file. Every case has the same
prompt; nothing in dimos is written for one task.

### RoboDojo's clock

RoboDojo's limit for a task is in control steps: one action is one step, 1/25 s of sim
time, and a task allows 200 to 1900 of them. RoboDojo steps only when a policy acts, so:

- **No step is taken while the arms are at rest.** The time the agent thinks uses none of
  the limit. "At rest" is: both arms are at their targets, or no joint has moved over the
  last steps (an arm that holds a load stops a little short). After a gripper target,
  RoboDojo steps until the gripper it observes stops changing, 15 steps at most.
- **The arms plan at RoboDojo's own limits:** 5 rad/s, its joint actuators' speed limit,
  and 10 rad/s², its planner's acceleration. The agent asks for less with `speed_scale`.
- **Motions play on RoboDojo's clock.** Isaac runs slower than the wall clock, so
  `RoboDojoConnection` sends each target of a trajectory when RoboDojo's clock reaches it.

### How an episode ends and is scored

1. The agent finishes. The eval sends "release".
2. The robot holds its last target for 25 steps, so objects come to rest.
3. The policy returns, and RoboDojo scores the scene as it is and writes `_result.json`.
4. The case's score is RoboDojo's: 1.0 for success, its stage points below that. The case
   passes on success. If RoboDojo sees success, or the step limit, before the agent
   finishes, the episode ends there.

The agent never gets the results file.

### Limits

- One fixed camera. Localize runs with one view; the wrist cameras are not used.
- The grippers read as they were last told, not as measured.
- One episode per case: the first layout of seed 0. RoboDojo's own protocol runs 25 or 50
  layouts per task.
- Three tasks add a third arm that RoboDojo drives itself (`make_kong`, `play_tic_tac_toe`,
  `imitate_sorting_sequence`); dimos does not model it.
- Learned grasps (`GraspGenXModule`) are in the blueprint, with the gripper measured off
  RoboDojo's finger meshes. It loads in the eval runs; its grasps are not checked on a
  RoboDojo scene.

## Run a case

You need RoboDojo installed with its assets ([Install & Download](https://robodojo-benchmark.com/doc/usage/install-download/)),
and `eclipse-zenoh==1.10.2` and `msgpack` in the simulator's Python.

```bash
export ROBODOJO_DIR=/path/to/RoboDojo
export ROBODOJO_EVAL_ENV=RoboDojo      # the simulator's env, as robodojo.sh --eval-env takes it
export ROBODOJO_POLICY_ENV=RoboDojo    # the policy server's env, as --policy-env takes it

dimos evals run dimos.evals.suites.robodojo \
    --agent dimos.evals.agents.dimos_agent --tags robodojo_stack_bowls
```

With RoboDojo in its Docker image, keep the checkout and its assets on this machine. On
top of RoboDojo's own `Dockerfile` the image needs:

- `eclipse-zenoh==1.10.2` and `msgpack` in the `RoboDojo` env (`pip install --no-deps`).
- An env for XPolicyLab's policy server, which needs a newer `websockets` than Isaac Sim
  allows: `conda create -n XPolicyLab python=3.11`, then `pip install -e XPolicyLab`.
  Set `ROBODOJO_POLICY_ENV=XPolicyLab`.
- `python utils/update_embodiment_config_path.py` run once in the container with the
  assets mounted writable: it writes the `curobo.yml` files RoboDojo loads.

Then:

```bash
export ROBODOJO_LAUNCHER=$PWD/dimos/simulation/robodojo/docker_launcher.sh
export ROBODOJO_IMAGE=robodojo:cuda12.8-dimos
export ROBODOJO_CONTAINER_RUNTIME=podman   # only for Podman; the default is docker
```

To run cases at the same time on one machine, give each its own `ZENOH_SCOUT_ADDR`, and
add `ZENOH_SCOUT_ADDR` to the agent's `passthrough_env`: without it the agents join one
zenoh group and see each other's robot.

By hand, in two terminals:

```bash
# 1. RoboDojo, from its checkout
python -m dimos.simulation.robodojo.install $ROBODOJO_DIR   # with dimos's Python
bash scripts/robodojo.sh eval --policy-dir XPolicyLab/policy/dimos_agent \
    --task stack_bowls --ckpt none --policy-env RoboDojo --env-cfg dimos_arx_x5 --eval-num 1

# 2. dimos
dimos --simulation robodojo run dual-x5-robodojo-sim
```
