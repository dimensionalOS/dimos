# Measuring command timing on a recorded G1 episode

This offline check measures the agreement between **published** commands
and reported actuator effort. A shift can absorb publication, transport,
sampling and solver phase. Attribution to an actual motor requires an
independent measurement. Keep physics parameters frozen during this check.

## Capture

Use the [normal simulator configuration](/docs/benchmarks/robot-loop-20261213/context-actions.md) with
`--choice recording=on`. The current recorder writes a session database
while it is running, including time outside episodes. Watch free space.
In Spatial Desktop, press R to start an episode and R to save it. A saved
episode marks operator intent. Review task success, camera quality,
interventions and the exact command producer separately. End the capture
before calculating a database digest.

On `pim/feat/g1-tote-learning-loop` at `6b57ebf5d1` the recorder taps
`imu` and `cmd_vel` alongside `joint_state`, `motor_command`,
`policy_command_record`, hands and cameras. Body feedback uses its message
clock. Drive commands are unstamped twists, so their times are recorder
receipt times. A brief velocity command schedule cannot reconstruct a
whole manipulation episode. `motor_command` uses its own Unix timestamp.
Policy evidence must match the timestamp and SHA-256 of the entire
encoded command. Never carry the previous identity across a gap.

For pose error, missing estimates and reception ages, see the
[separate localization check](/docs/benchmarks/robot-loop-20261213/localization.md).

## Reproduce the check

Use the existing DimOS Python environment and a recording you trust. This
example reads one function from the pinned [system identification
contribution](https://github.com/dimensionalOS/dimos/blob/fd45c005e440f53c6808bb7033f4ad862230e45f/dimos/navigation/sysid/plant.py).
The board equation takes complete arrays. No Go2 actuator parameters enter
the calculation. The external source stays outside the application. This
pending dependency is needed only to repeat this comparison.

```sh
git fetch origin ivan/feat/go2sim
WORK=$(mktemp -d)
git show fd45c005e440f53c6808bb7033f4ad862230e45f:dimos/navigation/sysid/plant.py > "$WORK/plant.py"
export RECORDING=/absolute/path/to/completed-session.db
python - "$WORK/plant.py" <<'PY'
from hashlib import sha256
from pathlib import Path
from runpy import run_path
import os
import sys

from dimos.evals.environments.lib.g1_effort import check_effort
from dimos.imitation.dataprep.core import inspect_episodes
from dimos.imitation.dataprep.schema import EpisodeExtractor
from dimos.memory.store.sqlite import SqliteStore

source = Path(sys.argv[1])
if sha256(source.read_bytes()).hexdigest() != "152804cd4170eb944e098beb3f953a30ea186547f38b5e9248414b80528aaa58":
    raise ValueError("Check the upstream plant revision")
pd_torque = run_path(str(source))["pd_torque"]
with SqliteStore(path=Path(os.environ["RECORDING"]), read_only=True) as db:
    episodes = inspect_episodes(db, EpisodeExtractor())
    episode = next(e for e in episodes.episodes if e.success)
    print(check_effort(
        db, episode, pd_torque, fit=(0, 24), validation=(33, 50),
        delays_s=[i * 0.001 for i in range(19)],
        max_command_gap_s=0.030, max_state_gap_s=0.010,
    ))
PY
```

Choose the intervals and grid before fitting a new capture. Use disjoint
motions, a single controller epoch, ordered feedback and all five motor
command vectors. Every delay uses the same observations. Score the last
command in force at each trial timestamp. Reject extrapolation and any
history window crossing a missing command, provenance mismatch or stale
reading. The result gives row counts for the two intervals and discontinuity
times in seconds from episode start. The minimum over the first interval
is evaluated once on the second interval against a zero-shift baseline.

## Browser rehearsal on December 13, 2026

Simulated run `20261213-062153-ec8c` used the installed DimOS wheel
at `6b57ebf5d1` and Spatial Desktop `pim/feat/contextual-actions` at
`c72481b`. Bundle SHA-256 was
`dc29d526ecf8a32c605017facd32761b574766ea82357d5fceed7b1186b7d07b`.
The private database SHA-256 was
`78f2180c430c7677dd0cd029c219da80c09fe9eda9ae93dc9388bd719302b55b`.

The 89.701 s saved episode included backing up, alignment, pickup, a
counter delivery, cancellation during withdrawal and three recovery
attempts. The first two stopped while relieving pressure. The third
cleared both hands and verified the stance. This is diagnostic evidence.
Exclude it from clean demonstration labels.

- Each of three cameras supplied 894 frames at 640 × 480. Maximum gap
  was 110 ms. The two feedback streams averaged 270.5 Hz for joints
  and 270.3 Hz for IMU. Both had a 58 ms gap.
- 4,484 motor rows and 4,483 policy records gave 4,483 exact matches.
  The sequence spanned 4,485 ticks. Gaps near 28.8 and 62.8 s remained
  visible. The 24 drive messages included three zero commands on release.
- The fit used 6,590 joint observations and excluded ten. On the grid
  from 0 to 18 ms, the lowest error was at zero, a search boundary.
  The validation interval included 4,667 rows and excluded one. Baseline
  and selected RMSE were both 0.2645 Nm.
- In a temporary copy, adding 8 ms to both the joint payload and its
  stored timestamp recovered 8 ms. The independent interval improved
  from 1.4628 to 0.2644 Nm with 4,668 rows. The original source was
  unchanged. This tests clock sensitivity in simulation only.

Before a robot comparison verify the IMU mount, common time base, joint
order, load, foot contacts and independent base sensing. The simulated
`main/base_link` IMU is pelvis based. Ivan's [G1
reader](https://github.com/dimensionalOS/dimos/blob/a7ed3d8692/dimos/robot/unitree/g1/sim/sysid/ingest.py)
uses a different torso setup and a separate Point-LIO trajectory.
Frame conversion needs measured extrinsics. Actuator model fitting and
real validation remain open.
