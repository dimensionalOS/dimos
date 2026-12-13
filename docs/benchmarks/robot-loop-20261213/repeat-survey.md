# Retesting the tabletop from new image observations

The [rehearsal](/docs/benchmarks/robot-loop-20261213/README.md) asked for a local
145 mm transfer. A second review of the same synthetic footage gave a
different height and exposed contact before alignment. This tests one
way that estimating the scene can change the outcome.

## Review and freeze

The first metric estimate used the near edge as a 940 mm reference.
Checking the other edge and the 300 mm long rim side independently
detected a −9.4 mm miss on the rim, over the 3% limit. Re-examining
the rim in five fresh views reduced it to −4.1 mm with the old table
points. We then repeated every point, including both floor contacts.
Two extra marks on a hidden corner would have been guesses. Those
views are absent. One far corner needed three more views to bound
leave-one-out sensitivity. The [video guide](/dimos/experimental/scene_cooking/VIDEO.md)
explains the checked image crops and separate measurements.

The final [review](/docs/benchmarks/robot-loop-20261213/repeat-review.json)
uses images from the same registered model. The resulting [survey](/docs/benchmarks/robot-loop-20261213/repeat-survey.json)
misses the independently measured lengths by −4.4 and −4.5 mm. The
hidden scene showed height error −2.1 mm, tote centre error 7.9 mm,
yaw error +0.04° and table length error +9.1 mm. Sensitivity to omitting
one observation is 6.3 mm at worst. The estimates share a camera
solution and one scale reference. They give no real-world accuracy bound.

## Physical outcome

The [record](/docs/benchmarks/robot-loop-20261213/repeat-evidence.json)
includes the fixed task, configuration and recording digests. Both
candidates use the same installed `2c5939b3ae` controller, 450 mm reach,
16 mm heel offset, frozen policy, task tolerances and physics. Only the
commanded alignment height differs. The existing bundle was evaluated
on development starts 1621 through 1624 by the command evaluator. The
autoresearch sessions submitted both candidates, reran development
on the revised one, then froze each for the same six new starts.

| Alignment | Development | Reserve | Post-open gaps among completed reserves | Airborne after release |
| --- | ---: | ---: | ---: | ---: |
| 45 mm | 3/4 | 5/6 | 0–70 ms | 3/5 |
| 55 mm | 4/4 | 6/6 | 4–20 ms | 2/6 |

For each completed placement, gaps are summed at 500 Hz. A gap means
less than the specified load on the support. A fully airborne interval
also requires no contact with the robot. The gate requires one full
second of stable support after separation. A pass can include transient
bounces before settling. Neither arm lost opposing contact in transport.
There were no drops, falls, interventions or joint torque violations.

The original stopped before release on seeds 1621 and 1744. A tilted
corner touched the support during alignment. The feedback law ceased
lateral correction and held the grasp. Higher alignment avoided that
failure on these cases. There is only one discordant pair on reserve.
Retire these seeds. Do not extrapolate to new tables or a later controller.

## Recreate the trial inputs

Start in this directory with the scene tools installed. The review,
survey and two candidate files originally ended at the closing brace.
The code below restores those bytes and verifies the four digests before
a trial. `table-alignment.json` is the 45 mm operator configuration used
for this comparison. The controller's package defaults differ.

```sh
export WORK="$(mktemp -d)"
python - <<'PY'
import hashlib, json, os
from pathlib import Path
from dimos.experimental.scene_cooking.tabletop import fit_table

work = Path(os.environ["WORK"])
data = json.loads(Path("repeat-evidence.json").read_text())
for item in ("review", "survey"):
    raw = Path(f"repeat-{item}.json").read_bytes().removesuffix(b"\n")
    assert hashlib.sha256(raw).hexdigest() == data[f"{item}_sha256"]
    (work / f"{item}.json").write_bytes(raw)
spec = data["protocol"]["table_fixture"]
fixture = fit_table(work / "survey.json", clear_interval_m=(-0.15, 0.06),
                    review=spec["review"])
assert fixture.model_dump(mode="json", exclude_none=True) == spec
(work / "fixture.json").write_text(fixture.model_dump_json(indent=2))
cfg = json.loads(Path("table-alignment.json").read_text())
for name in ("original", "higher"):
    if name == "higher":
        cfg.update(name="alignment55", table_alignment_height=0.055,
                   hypothesis="A tilted corner contacted the lower measured table while moving laterally in free space. End alignment 10 mm higher to avoid premature support. Retain all contact, pose, velocity, height and terminal gates.")
    raw = json.dumps(cfg, indent=2).encode()
    assert hashlib.sha256(raw).hexdigest() == data[name]["config_sha256"]
    (work / f"{name}.json").write_bytes(raw)
PY
```

Use the version, seeds and table from `repeat-evidence.json` for historical
comparison. The controller has since changed. Fresh runs require a fresh
bundle. The recorded table review covers a line across the surface.
Do not infer depth clearance from measured table dimensions alone.
