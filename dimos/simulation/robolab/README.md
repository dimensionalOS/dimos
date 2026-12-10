# RoboLab

[RoboLab](https://github.com/NVlabs/RoboLab) is NVIDIA's manipulation benchmark: 120
tabletop tasks for the DROID robot (Franka Panda arm, Robotiq 2F-85 gripper) in Isaac Sim.
RoboLab judges every episode itself.

This folder lets the dimos agent and manipulation stack drive RoboLab's robot. The suite
`dimos.evals.suites.robolab` has one eval case for each of the 120 tasks.

## How it works

dimos does not run Isaac Sim. RoboLab runs the scene, the robot, the physics and the
grader, in its own Python. dimos connects to it as a policy, the same way a learned policy
on RoboLab's leaderboard does.

```
 RoboLab's Python (Isaac Sim 5.0, Python 3.11)        dimos
 ┌──────────────────────────────────────┐            ┌─────────────────────────────────┐
 │ RoboLab eval loop                    │   state    │ RoboLabConnection               │
 │   scene, robot, physics, grader      │ ─────────> │   joint state to the coordinator│
 │                                      │   camera   │ RoboLabSimModule                │
 │ runner/run.py                        │ ─────────> │   color, depth, camera_info, tf │
 │ runner/dimos_client.py (DimosClient) │    cmd     │                                 │
 │                                      │ <───────── │ coordinator, manipulation,      │
 └──────────────────────────────────────┘   zenoh    │ localize, grasps, agent         │
                                                     └─────────────────────────────────┘
```

| File | Runs in | What it does |
|---|---|---|
| `runner/run.py` | RoboLab | Starts RoboLab's own evaluation of one task, with depth on one camera. |
| `runner/dimos_client.py` | RoboLab | A RoboLab `InferenceClient`. Each sim step it sends the observation out and steps with the last target dimos sent. It imports nothing from dimos. |
| `protocol.py` | dimos | The message format and the zenoh session. |
| `robolab_connection.py` | dimos | The arm and gripper as a `ConnectionModule`, for the coordinator. |
| `robolab_sim_module.py` | dimos | The camera as a dimos depth camera. |

### Messages

msgpack over zenoh, on one TCP endpoint (default `tcp/127.0.0.1:7448`), under the key
prefix `robolab/`:

| Key | Direction | Content |
|---|---|---|
| `state` | RoboLab to dimos | Step, sim time, the 7 arm joints, the gripper (0 open to 1 closed). One for each sim step, and every 0.2 s while the sim is paused. |
| `camera` | RoboLab to dimos | One RGB-D frame of the left over-shoulder camera, its intrinsics and its pose in the world. |
| `status` | RoboLab to dimos | Episode start and end. |
| `cmd` | dimos to RoboLab | A target for the 7 arm joints and the gripper, or "release" when dimos is done. |

The bridge never sends the task's success, the object poses or the task name.

### Sim time

RoboLab's time limit for a task is in sim time. Two rules keep it fair:

- **The sim pauses while the arm is at rest.** The time the agent thinks does not count,
  as for a policy that answers at once. "At rest" is: the arm is at its target, or no
  joint has moved for 15 steps (an arm that holds a load stops a little short of its
  target).
- **Motions play on RoboLab's clock.** Isaac runs about 3.5 times slower than the wall
  clock on an L4 GPU, so `RoboLabConnection` sends each target of a trajectory when
  RoboLab's clock reaches it.

### How an episode ends and is graded

1. The agent finishes. The eval sends "release".
2. The robot holds its last target for 30 steps, so objects come to rest.
3. RoboLab's time limit ends the episode, and RoboLab writes one row to
   `episode_results.jsonl`.
4. The case passes when that row has `"success": true`. If RoboLab sees success before
   the agent finishes, the episode ends there.

The agent never gets the results file.

### Limits

- The gripper is open or closed only, as in RoboLab's DROID action space. dimos still
  reads the measured finger position.
- One fixed camera. Localize runs with one view.
- The robot model dimos plans with is `data/robolab_droid`, built from the upstream Franka
  and Robotiq descriptions. Nothing is taken from RoboLab's scene files.

## Run the benchmark in Docker

One container runs one case: RoboLab's runner and dimos, side by side.

You need:

- An NVIDIA GPU. One case takes 7 to 8 GB of GPU memory. One L4 (24 GB) runs two cases at
  the same time.
- Docker with the NVIDIA container toolkit (steps 1 and 2 of the EC2 runbook in
  [evals-docker.md](/docs/usage/evals-docker.md)).
- About 150 GB of disk: RoboLab's checkout with assets is 28 GB, its image 38 GB, the
  eval image 74 GB.
- An API key for the agent's model, for example `OPENAI_API_KEY`.

1. Get RoboLab v0.3.3 with its assets, and build its image:

   ```bash
   git clone --branch v0.3.3 https://github.com/NVlabs/RoboLab.git
   cd RoboLab && git lfs pull
   docker build -t robolab:0.3.3 -f docker/Dockerfile .
   ```

2. From the dimos repo root, build the eval image. It takes RoboLab's checkout and assets
   from the image of step 1:

   ```bash
   docker build -t dimos-evals:robolab -f docker/evals/Dockerfile.robolab \
       --build-arg ROBOLAB_IMAGE=robolab:0.3.3 .
   ```

3. Unpack the robot model and the segmentation model on the host. The image has no
   `data/` folder; the container reads the host's:

   ```bash
   uv run python -c "from dimos.utils.data import get_data; get_data('robolab_droid'); get_data('models_edgetam')"
   ```

4. Point `dimos evals run --docker` at the image and the RoboLab overlay:

   ```bash
   export EVALS_IMAGE=dimos-evals:robolab
   export COMPOSE_FILE=docker/evals/compose.yaml:docker/evals/compose.robolab.yaml
   export OPENAI_API_KEY=...
   ```

5. Run one case:

   ```bash
   dimos evals run --docker dimos.evals.suites.robolab --tags robolab_banana_in_bowl \
       --agent dimos.evals.agents.dimos_agent \
       --set provider=openai --set model=gpt-6-astra --set thinking=medium --set max_steps=150
   ```

   The command prints the container's name and returns. `docker logs -f <name>` follows it.
   The arm should pick up the banana and put it in the bowl. A case takes about 15 minutes.

Each case has these tags: its own id (`robolab_banana_in_bowl`), its difficulty (`simple`,
`moderate`, `complex`), its scene (`scene_...`) and RoboLab's attributes.

### All 120 tasks

Start one container for each case, two at a time on one L4:

```bash
uv run python -c "from dimos.evals.suites.robolab import SUITE; print('\n'.join(c.id for c in SUITE))" > cases.txt
while read -r case; do
    while [ "$(docker ps --format '{{.Names}}' | grep -c -- '-robolab$')" -ge 2 ]; do sleep 15; done
    dimos evals run --docker dimos.evals.suites.robolab --tags "$case" \
        --agent dimos.evals.agents.dimos_agent \
        --set provider=openai --set model=gpt-6-astra --set thinking=medium --set max_steps=150
    sleep 20
done < cases.txt
```

### Results

Under `EVAL_RUNS_DIR` (default `docker/evals/eval-runs`):

| Path | Content |
|---|---|
| `dimos/evals/run-<stamp>-<id>/results.jsonl` | The score of the case: 1.0 pass, 0.0 fail. |
| `dimos/robolab/robolab-<task>-<id>/results/episode_results.jsonl` | RoboLab's own row for the episode. |
| `dimos/robolab/robolab-<task>-<id>/runner.log` | RoboLab's log. Read this first when a case ends in an error. |

The benchmark score is the number of cases with score 1.0, out of 120.

## Run without Docker

On a machine that has both dimos and RoboLab installed (RoboLab's README, with its
`isaac50` extra). These are the steps the container does; they have only been run inside
the container.

1. Install what the runner imports into RoboLab's Python:

   ```bash
   uv pip install --python <RoboLab>/.venv/bin/python eclipse-zenoh==1.10.2 msgpack==1.1.2
   ```

2. Tell dimos where RoboLab is, then run a case with no `--docker`:

   ```bash
   export ROBOLAB_PYTHON=<RoboLab>/.venv/bin/python ROBOLAB_DIR=<RoboLab>
   dimos evals run dimos.evals.suites.robolab --tags robolab_banana_in_bowl \
       --agent dimos.evals.agents.dimos_agent
   ```

To drive the robot by hand, start the two sides yourself:

```bash
# Terminal 1, in RoboLab's checkout
PYTHONPATH=<dimos>/dimos/simulation/robolab/runner OMNI_KIT_ACCEPT_EULA=YES \
    .venv/bin/python <dimos>/dimos/simulation/robolab/runner/run.py \
    --headless --task BananaInBowlTask --num-runs 1

# Terminal 2, in the dimos checkout
dimos --simulation robolab run droid-robolab-sim droid-robolab-graspgenx
```

The runner listens on `tcp/0.0.0.0:7448` (`--listen`). When it runs on another machine,
give its address to both modules: `--robolabconnection.address` and
`--robolabsimmodule.address`.
