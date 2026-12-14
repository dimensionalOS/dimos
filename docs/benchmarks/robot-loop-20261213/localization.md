# Comparing a recorded pose with an independent reference

Use the [G1 recording workflow](/docs/benchmarks/robot-loop-20261213/recording.md) and
`--choice localization=pointlio_validation` on the MuJoCo backend to record
a live estimate alongside simulator control. To preserve the mounted IMU
and unmodified scans for diagnosis, add
`--main-g1sonicrecorder.record-lidar-inputs=true`. These add several MB per
second. The body IMU is a separate instrument. The operator's recording
marks bound the episode in a larger session database.

One initial alignment uses the simulated spawn. The estimate then evolves
on its own. This is a relative motion check. For a field recording supply
an independently measured reference, the same parent and child frames and
a shared time base. Do not compare the output of one sensor to itself.

```sh
export RECORDING=/absolute/path/to/completed-session.db
python - <<'PY'
import os
from pathlib import Path
import numpy as np
from dimos.evals.environments.lib.odometry import compare_odometry
from dimos.imitation.dataprep.core import inspect_episodes
from dimos.imitation.dataprep.schema import EpisodeExtractor
from dimos.memory.store.sqlite import SqliteStore

with SqliteStore(path=Path(os.environ["RECORDING"]), read_only=True) as db:
    for episode in inspect_episodes(db, EpisodeExtractor()).episodes:
        rows = compare_odometry(
            db, episode, reference="odom", estimate="estimated_odom",
            max_reference_gap_s=0.030,
        )
        print(episode.id, "matched", sum(r.position_m is not None for r in rows), "of", len(rows))
        print("largest estimate interval (s)", max(np.diff([r.time_s for r in rows]), default=None))
        for field in ("position_m", "orientation_rad", "velocity_m_s", "reception_age_s"):
            samples = [(getattr(r, field), r.time_s) for r in rows if getattr(r, field) is not None]
            if samples:
                values, times = zip(*samples)
                print(field, "median/p95/peak", np.percentile(values, [50, 95, 100]),
                      "peak time (s)", times[np.argmax(values)])
PY
```

Every estimated capture remains visible. Between nearby reference
timestamps, interpolate position linearly and orientation along the
shortest arc. Rotate child-frame linear velocities to the parent frame
before interpolating. Use an exact reference even next to a hole. Leave
errors missing outside overlap and across wider gaps. Repeated reference
stamps must agree on all values used. Pose comparison never fits a clock
shift or a trajectory alignment. Signed reception age includes processing,
clock offset and delivery to the recorder. It is not network latency.

## Indoor G1 trials on December 13, 2026

dimOS branch `pim/feat/g1-tote-learning-loop`, Spatial Desktop branch
`pim/feat/contextual-actions` at `eaada1c`. X requested each action during
counter delivery. The drive used S, E, Q, W and key release. Control used
simulator observations for delivery and live estimated odometry for the
drive. The latter mode currently omits object actions. No hardware runs.

| Run | dimOS | Interaction | Pairs / estimates | Position median / p95 / peak (mm) |
| --- | --- | --- | ---: | ---: |
| bbb3 | `ff6ac01457` | Delivered | 1367 / 1383 | 7.8 / 40.0 / 125.4 |
| 5f66 | `d2e0723128` | Lost grasp | 745 / 750 | 4.1 / 124.1 / 155.8 |
| 9621 | `d2e0723128` with revised weight | Delivered | 1318 / 1329 | 3.1 / 5.2 / 9.5 |
| 97ce | `0eaa398bf5` | Drove and turned | 286 / 286 | 2.8 / 4.2 / 6.5 |
| 1a19 | `0eaa398bf5` | Delivered | 1430 / 1432 | 2.0 / 3.5 / 8.4 |

**Why the preset changed.** Simulated Livox points have one timestamp per
scan. In the pinned Point-LIO core revision `22a5403`, the dense branch of
the filter in `rust/src/ieskf.rs` multiplies information by the parameter
named `lidar_meas_cov`. The sparse branch uses it as a variance. On these
dense indoor scans we tested 100 in place of 0.01. In a separate experiment
we fed the same captured cloud and sensor IMU to a fresh estimator twice
in order of receipt. In 5f66 the peak fell from 142 to 10 mm, and in
9621 from 309 to 17 mm. Reinitializing changes the map and history, so
these replay results differ from the live numbers. This preset is confined
to the G1 simulation. Verify outdoor, sparse and rolling scans separately.

**Timing.** A physics worker collection took 16.7 ms of a 19.7 ms step.
Separately, a controller collection interrupted processing for 18.8 ms
while the recorded sensor continued at 2 to 6 ms intervals. The single-slot
IMU subscriber lost samples and control stopped in 3a77. The simulated
robot fell. The estimated-root subscriber now keeps up to 16 samples for
integration. All motor topics retain latest-only delivery. A genuine
capture gap above 20 ms still stops both Global trackers.

**Recording.** In 9621, 17 policy sequence numbers were absent and 3350
of 3351 command payloads matched the timestamp and digest of a published
receipt. In 1a19, 3630 consecutive commands matched over 72.6 s. The three
cameras each recorded 723 frames. Gaps in lidar estimates and motor commands
require separate checks. The longest interval between estimates was still
102 ms, and two lacked a sufficiently close pose reference. Inspect both
before fitting any plant. A successful delivery does not establish
drop-free capture or reliable grasping.

The runs used installed wheels, the declared ONNX tracker and native
binaries built from the locked Cargo sources. Validation of the native
package through the release build remains open.
