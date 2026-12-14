# From a placement in Desktop to a fresh evaluation

## Try it in simulation

Use [the existing kitchen blueprint](/docs/benchmarks/robot-loop-20261213/context-actions.md#run)
with recording enabled. For a table evaluation use a [reviewed
fixture](/docs/benchmarks/robot-loop-20261213/repeat-survey.md) and its
recorded initial position. Open Control, arm the simulation, press R and
confirm **Pick up** with X. Once lifted, cycle to the table, click a
point in the patch and confirm the preview with X. Wait for the placement
result, press R again and open Record.

**Review as a routine** opens Build with the matching choices from this
operator. Review the objects and destination before saving. This copies
verbs and targets only. Each new execution rechecks the world. The button
requires the most recent saved episode, a current menu and an uninterrupted
sequence of manual choices with matching provider results. A different
operator, a failed action, an unfinished grasp, a disconnected page or a
drive between steps can make the shortcut unavailable. Build is always an
option for authoring.

The panel reports what this page observed. A save is a recording marker.
Only the recorded stream can establish which results were captured. Both
views can miss a short event between observations.

## Recover a task from a recording

Use a trusted session database with the corresponding message types.
Stop recording before hashing the file. The recorder can keep writing
outside an episode. From dimOS `ff6ac01457` or later, inspect every
receipt before choosing the placement. In this example the first episode
is the one from the far-row experiment below.

```python
from pathlib import Path

from dimos.evals.environments.g1_tote import recorded_table_conditions
from dimos.evals.environments.lib.recorded_actions import recorded_actions
from dimos.imitation.dataprep.core import inspect_episodes
from dimos.imitation.dataprep.schema import EpisodeExtractor
from dimos.memory.store.sqlite import SqliteStore

with SqliteStore(path=Path("session.db"), read_only=True) as db:
    episode = inspect_episodes(db, EpisodeExtractor()).episodes[0]
    actions = recorded_actions(db, episode)
    for item in actions:
        print(item.result.id, item.result.action, item.result.state, item.result.detail)
        print(item.run_id, item.step, item.start_window_s, item.end_window_s)
    conditions = recorded_table_conditions(
        db, episode, actions[1].result.id, wait_s=4.0, transport_distance_m=0.11
    )
```

The general reader binds by controller action ID and routine step. Old
recordings without the binding remain unlinked. A later loss can supersede
a successful pickup. The G1 function requires an observed pickup and
placement on one surveyed table in the simulator, consistent candidate
and frame, and the original supported tote pose. It checks the stored
object observations through the start of placement. Gaps over 100 ms in
that stream and transition gaps over 500 ms in the sampled actions are
rejected. The chosen wait must be a whole number of 20 ms control periods
within the interval the samples permit.

Use these conditions to populate a **new table protocol**. Choose the
budget, new seeds, minimum displacement, acceptance rules and candidate
changes separately. Never inherit a counter gait or quaternion. A failed
placement can still identify a meaningful goal. A fresh rollout gets
its own physical grade. This test begins with a settled robot and tote
at the reviewed pickup and measures one choice. It does not reproduce
the approach or the operator's precise control timing.

## Two live attempts and a comparison

In simulator run `e67f` the operator chose **145 mm left, 50 mm farther
away**. The centre moved 144 mm and settled 9.1 mm from the requested
spot. The episode lasted 55.50 s with 554 frames per camera. The two
provider receipts bound the pause between lift and placement to
3.668–4.027 s. A four-second pause is consistent with those observations.

The [evidence](/docs/benchmarks/robot-loop-20261213/operator-evidence.json)
includes that recording's digest, the frozen conditions, artifacts and
checks on all 22 new trials. The four settings isolate two factors
previously [changed together](/docs/benchmarks/robot-loop-20261213/depth-comparison.md).
The torso turn, model, contact settings and placement checks stay fixed.
The stance factor includes both reach and heel offset.

| Setting | Reach and heel setback | Shoulder contribution | Development | Strict | Reserve | Strict |
| --- | --- | --- | --- | --- | --- | --- |
| A, exact Desktop bundle | 445 and 0 mm | Full | 3/3 | 2/3 | 5/5 | 4/5 |
| B | 450 and 16 mm | Half | 3/3 | 0/3 | Unselected | Unselected |
| C | 450 and 16 mm | Full | 3/3 | 1/3 | 3/5 | 2/5 |
| D | 445 and 0 mm | Half | 2/3 | 0/3 | Unselected | Unselected |

The strict score adds zero unsupported solves at 500 Hz and a maximum
40 ms interruption of opposing grip. C won the development comparison
among alternatives. Both A and C were frozen before testing either on new starts.
C stopped twice before release at 39.0 and 38.2 mm error against a 25 mm
limit. Its three successes ended closer to target than A's five. A finished
8.3–13.0 mm from target and had one 2 ms unsupported interval. Keep A.
All five A transfers show momentary loss of table contact after opening
began, sometimes while a finger still supported the tote.

There were no falls, drops, interventions or over-limit joint steps.
The trials consumed 1,049.72 simulated seconds and 697.44 summed evaluator
seconds. They used privileged state on one synthetic survey. This reserve
is public development history. Use fresh starts for subsequent selection.

A separate live run `dcf5` on a fresh install at `ff6ac01457` and
Spatial Desktop `0dd3f58` initially timed out. The first saved episode
has no observed action, and a request was rejected as expired before
dispatch. In the next episode **145 mm left, 50 mm closer** succeeded
with 6.0 mm error. Record showed both successes and opened Build on the
chosen point. The staged data for these early runs omitted the simulated
lidar scan pattern. Treat them as manipulation tests only.

For a separate asset directory include `go2_sim/mid360_pattern.npz` for
the Mid-360. In fresh run `83cd` the browser observed all three cameras and
lidar at 10 Hz. The global map updated roughly every five seconds as
configured. The separate lidar IMU dropped samples when the world was
5–7 ms behind. The controller reads the body IMU. The local install used
a separately built native mapper and the project dependency overrides.

## Reproduce the frozen trials

Use the [paired setup](/docs/benchmarks/robot-loop-20261213/carry-comparison.md#reproduction)
with the wheel and lock at `source`. Write `protocol` from the evidence
using `json.dumps(protocol, indent=2) + "\n"` to `choice_protocol.json`.
Write `suite_source` verbatim to `measured_choice.py` in the same working
directory. Check both file digests against `installed`. Generate the
candidate bundles with `dimos.robot.unitree.g1.tote_artifact` from each
`candidates[letter].config` at that revision and check their digests.
Use the normal command evaluator with suite `measured_choice` and agent
`dimos.evals.agents.g1_tote`. The control session contains A and the
search session contains B, C and D in order. Each has three development
and five held-out trials per selected candidate. The selected session
indices are 1 and 2. Verify the same initial state digest per seed and
the same scene and plant across all four candidates.
