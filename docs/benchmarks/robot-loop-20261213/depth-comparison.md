# Use one pickup for all three table depths

The [stance comparison](/docs/benchmarks/robot-loop-20261213/pickup-comparison.md)
showed how changing the approach changed the counter transfer. The earlier
stance recovered more counter deliveries but stopped short on a deeper
table target. The operator chooses a destination **after** the lift, so we
cannot select a pickup with knowledge of the destination.

## Experiment

Use the [second survey](/docs/benchmarks/robot-loop-20261213/repeat-survey.md)
and the same small tote in an empty simulated work area. Each arm uses
one grasp for all destinations. Every target is 145 mm left. The depth
relative to the pickup is 50 mm farther from the operator, unchanged or
50 mm closer. After a successful lift the program waits 5 s with the
controller running. The placement check requires a transport of at least
110 mm, final position and angle within the recorded tolerance, release
and one second of stable support.

* **Base** uses the operator candidate and implementation at
  `0eb545268f`, 450 mm reach, 16 mm heel setback, half of the remaining
  forward reach allocated to the shoulders and no extra turn.
* **Face** uses `7c5b01f38e`, 445 mm reach, no heel setback and full
  shoulder contribution to the remaining forward reach. As the torso
  leans for a longer reach it turns halfway toward the load, bounded
  by the lean. Both wrists retain the same world goals for the object.

The comparison tests the combined change. Preliminary no-wait trials
on the far row stopped 30.6 and 34 mm short of the carry target after
restoring the stance alone. Increasing shoulder pitch passed one start
and stopped the other at 25.4 mm. The tolerance stayed at 25 mm.
Adding side lean produced repeated support gaps. A turn passed both.
These preliminary trials helped choose the parameters. The paired
comparison below uses the operator pause throughout.

## Results

Six independent sessions, two per row. Both versions passed all six
development trials, three each under the strict check. Freeze both
archives before evaluating seeds 61901 through 61904 at each depth.
These are **four starts in one scene**, repeated across three targets.

| Depth | Base | Face | Strict base | Strict face |
| --- | ---: | ---: | ---: | ---: |
| Farther | 2/4 | 4/4 | 2/4 | 3/4 |
| Same | 3/4 | 4/4 | 2/4 | 4/4 |
| Closer | 4/4 | 4/4 | 1/4 | 3/4 |
| Total | 9/12 | 12/12 | 5/12 | 10/12 |

The strict check adds zero time without robot or environmental support
at 500 Hz and no pinch interruption over 40 ms before first support.
There were no falls, interventions or over-limit joint steps. None of the
three failed baseline transfers reached the release phase. The new
placements ended 3.74 to 13.17 mm from target in the table plane.
Two runs had 2 and 8 ms of unsupported time. Every new placement on the
reserve showed a brief interruption in table support after opening began,
including some where the fingers remained in contact. The strict gate does
not certify a continuous transfer of load from fingers to table.

These 36 attempts consumed 1,777.52 s of simulation and 1,348.23 s
summed over the individual evaluators. They used privileged state,
a rigid tote and assumed contact properties. This result is specific to
the surveyed proxy, short wait, measured geometry and controller.
The [longer pause](/docs/benchmarks/robot-loop-20261213/choice-pause.md)
and free walking to the pickup are separate tests.

## Reproduce

Use the [paired setup](/docs/benchmarks/robot-loop-20261213/carry-comparison.md#reproduction)
and [receipts](/docs/benchmarks/robot-loop-20261213/depth-evidence.json).
Use the G1 wheel, lock and model associated with each `source`.
For the base use its packaged `small_tote.json`. For the other arm write
`candidate_config` to an input JSON. In each working directory use
`json.dumps(rules, indent=2) + "\n"` for the target protocol and verify
its digest. Keep the descriptive fields inherited from the earlier
survey. This study's task, training and held-out arrays, pause and
selection fields govern the 36 trials. Load it using the
[surveyed suite](/docs/benchmarks/robot-loop-20261213/surveyed_table.py)
with the encoded protocol in the file it names. Use one candidate,
two development trials and four held-out trials per session.
All paired runs had identical initial state and compiled plant hashes.
Raw scene hashes differ. Reproducing each USD from the installed wheels
and replacing each absolute environment prefix with `ENV` gives the
same byte digest in both builds. Preserve the original digests too.
