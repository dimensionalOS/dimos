# Holding a tote while the operator chooses

**What failed.** A Desktop operator can pause after a lift. The original
60 s motion budget expired during the pause. At `ab8134c6c0` verified
waits no longer spend the active execution budget. Contact, clock and
observation checks continue. That exposed a second problem. In run
`20261213-084205-5ecb-unitree-g1-sonic-wbc` the tote lost 10.75 mm of
height over 62.5 s while the grip estimate stayed above 18 N. When the
operator chose 145 mm left and 50 mm closer, the tote aligned within
2 mm horizontally, lost the left pinch during descent and missed by
31.4 mm. The panel offered recovery under support. X released the tote
and reset the stance. In this same simulation a short wait and a second
attempt at that spot ended within 7.6 mm. Changing the pickup pose in
a recovery prevents treating this as a controlled comparison.

## Reproducing the wait

The [cases and hashes](/docs/benchmarks/robot-loop-20261213/choice-evidence.json)
use the [second video survey](/docs/benchmarks/robot-loop-20261213/repeat-survey.md)
and an explicitly reviewed empty patch. The simulation has one 300 × 200 × 150 mm,
850 g tote. For each of two development seeds, keep the same initial conditions,
controller, physics, task and destination. The recorded joint and object positions
agree through the common wait in the two stock trials of each pair. The 50 Hz
program stays in the measured lift while 500 Hz physics continues. After the
declared wait the program resumes where it stopped.

| Change to the grasp | Wait | Destination | Passed | Observation |
| --- | ---: | --- | ---: | --- |
| Stock | 6.8 s | Near | 2/2 | Final errors 7.43 and 7.48 mm |
| Stock | 62.5 s | Near | 0/2 | Both dropped in transport |
| Start 12 mm lower | 62.5 s | Near | 0/2 | Both held on, clearance fell to 47 mm |
| Also restore the elevated wrist goal | 62.5 s | Near | 2/2 | Final errors 3.74 and 7.96 mm |
| Same compensated grasp | 6.8 s | Near | 2/2 | Final errors 6.29 and 6.21 mm |
| Same compensated grasp | 6.8 s | Far | 0/2 | Carry stopped 37.7 and 36.1 mm short |
| Compensate a 20 mm deeper grasp | 62.5 s | Near | 2/2 | Hand pressed the rim before closing for about 2.8 s |

Near and far both target 145 mm left. Depth moves 50 mm toward or away
from the operator. The simulated pickup locations differ by only a few
millimetres across seeds. All trials here are for diagnosis. No new
reserve seeds were consumed. Do not rank these against the earlier
straight transfer or the counter study.

**What the force reading missed.** Replaying measured configurations
against the original collision meshes in the tote frame gives the depth
of the lowest vertex of each finger below the 150 mm rim. The shallowest
of those four pad depths went from 17.2 to 15.5 mm after the short wait
and to 5.2 mm after the long one. The long wait cost 11.1–11.2 mm of
object height. The left and right pinch readings were still above 18 N.
A 12 mm deeper grasp preserved 11.7–12.1 mm at the shallowest pad, with
similar height loss. Depth approximates engagement. It does not measure
the contact patch. The [MuJoCo modeling guide](https://mujoco.readthedocs.io/en/latest/modeling.html)
describes slow slip under soft contact. These trials cannot separate
solver creep, hand vibration and geometry. No contact or solver settings
changed. Physical behavior remains untested.

**Decision.** Keep the stock configuration. The compensated 12 mm change
failed both deeper transfers. The 20 mm change raised peak support from
8.34 N to 23.97–24.76 N before closing. A binary task score would accept
that press. Even successful compensated placements had 6–16 ms of
interrupted support after opening before settling. Future comparisons
should include the operator delay, pre-close loading and both sides of
the surface.

## Repeat one case

Use a source checkout at `40c5728725` with the simulation assets available.
From this directory the following creates a separate evaluation in a new
temporary folder. Repeat for the other case and seed indices. The
editable checkout supports development diagnostics. Use installed, verified
bundles for [candidate comparisons](/docs/benchmarks/robot-loop-20261213/README.md).

```sh
export WORK="$(mktemp -d)"
python - <<'PY'
import hashlib, json, os
from pathlib import Path

case_index, seed_index = 1, 0
evidence = json.loads(Path("choice-evidence.json").read_text())
case = evidence["cases"][case_index]
target = Path(os.environ["WORK"])
params = json.loads(Path("../../../dimos/robot/unitree/g1/assets/small_tote.json").read_text())
params.update(evidence["candidate_edits"][case["candidate"]])
raw = (json.dumps(params, indent=2) + "\n").encode()
assert hashlib.sha256(raw).hexdigest() == case["results"][seed_index]["candidate_sha256"]
(target / "candidate.json").write_bytes(raw)
p = evidence["protocol"]
for key in ("name", "declared_before_search", "destination_position", "lift_choice_wait_s"):
    p[key] = case[key]
(target / "table_protocol.json").write_text(json.dumps(p, indent=2))
(target / "surveyed_table.py").write_bytes(Path("surveyed_table.py").read_bytes())
(target / "run").mkdir()
(target / "input.json").write_text(json.dumps(dict(
    artifact=str(target / "candidate.json"), directory=str(target / "run"),
    split="dev", index=seed_index,
)))
PY
cd "$WORK"
ORT_DISABLE_TELEMETRY=1 python -m dimos.evals.autoresearch \
  --suite surveyed_table --agent dimos.evals.agents.g1_tote < input.json
```

Check the emitted score and physical result. A successful runner exit
can still mean a drop. The recorded XY distance is the Euclidean norm
at the end, including for interrupted trials. Yaw is in world degrees.
The grader tests 15 mm **per axis**, lift above 50 mm, travel of at
least 128.38 mm, orientation, velocity and one second of stable hands-free
support. A momentary loss of support does not by itself fail the final
dwell. The evidence includes individual recording, metric and manifest
hashes. Full private recordings are kept outside the repository.
