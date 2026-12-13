# Counter placement after the last loaded step

**Simulation experiment, December 13, 2026.** The previous
[paired comparison](/docs/benchmarks/robot-loop-20261213/stance-comparison.md) found six
stops when the right wrist's required correction exceeded 120 mm.
Keep that limit. The question here is whether the pose at the end of
the carry leaves enough room to lower the tote.

Use DimOS `0eb545268f1865b3d3b0fd67e0f79cab9d1e3eff` for the
implementation **and** for the base file named in the records.
The [experiment](/docs/benchmarks/robot-loop-20261213/descent-experiment.json)
includes the protocol, candidate deltas, environment and source hashes.
The [development trials](/docs/benchmarks/robot-loop-20261213/descent-development.json)
include per-run measurements and recording hashes.
One autoresearch session per candidate. Two retired failures and two
fresh starts for development. Eight candidates on the same four seeds,
no repeat attempts. Evaluate with the same plant, timing, tracker,
contact tests and action limits.

**Protocol issue.** The frozen copy of `allowed_candidate_changes`
retained language from the earlier walking study. That field describes
a pickup comparison and gait changes. It contradicts the task, selection
rule, baseline and the session notes for this experiment. We retain the
original file and hash. This is exploratory evidence. The actual changes
are below. A future confirmatory test needs a fresh, consistent protocol
and new starts.

## Development

All arms use 445 mm reach, zero heel setback and a reach fraction of
one for the separate tabletop path. Only the settings below differ.
An **early** trial made contact over 0.5 N with a support after lift
and before the commanded descent. We withhold any such pass from the
delivery count, including two results for drift. Strict also requires
no airborne sample after lift and no pinch gap over 40 ms before first
support at 500 Hz. A gap in table support while still touching a gripper
is reported separately. It can occur even on strict passes.

| Setting | Change | Raw 50 Hz | Early starts | Delivered | Strict delivered | Air, ms |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| prior15 | 70 mm torso advance | 0 | 3 | 0 | 0 | 0 |
| drift15 | Compensation per metre 0.20, 0.69 | 3 | 3 | 1 | 0 | 2 |
| drop15 | Hover at 58 mm | 0 | 4 | 0 | 0 | 0 |
| posture15 | 40 mm torso advance | 4 | 0 | 4 | 3 | 2 |
| relief15 | 40 mm plus 10 mm relief | 4 | 0 | 4 | 2 | 6 |
| soft15 | 40 mm plus 20 mm relief | 4 | 0 | 4 | 2 | 16 |
| long15 | 40 mm, 10 mm relief, 3 s descent | 4 | 0 | 4 | 2 | 6 |
| free15 | 40 mm, 10 mm relief, 20 mm withdrawal | 2 | 0 | 2 | 0 | 44 |

The right wrist was already offset back by 48 to 56 mm in the original
four approaches. The required correction including compensation was
121 to 131 mm. Advancing the torso by 40 mm reduced the earlier offset
to 22 to 32 mm and total correction to 86 to 99 mm. The first changed
command in all four pairs occurred at tick 1707, 34.14 s into the
program. The recorded joint and tote states first differed at tick
1708. Earlier differences in walking cannot explain this result.

Freeze prior15 and posture15. The other four variations on posture15
all had fewer strict passes. Raising the wrists on opening (free15)
produced three graded drops across two starts. The one airborne sample
for posture15 came 2,766 ms after release began. Peak support during
the last three seconds of the approach through the end of the task
was 81 to 125 N. Neither a low final position error nor a pass excludes
an impact. Continuous contact after opening remains a separate problem.

## Fresh comparison

The [reserve evidence](/docs/benchmarks/robot-loop-20261213/descent-reserve.json)
contains the 20 fresh starts. The initial state, scene and plant hashes
agree within all ten pairs. Seeds 76101 to 76110 are now retired.

| Setting | Change | Raw 50 Hz | Early starts | Delivered | Strict delivered | Air, ms |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| prior15 | 70 mm torso advance | 7 | 2 | 7 | 1 | 24 |
| posture15 | 40 mm torso advance | 8 | 0 | 8 | 5 | 132 |

Three prior15 runs hit the correction limit. The reduced advance
kept all ten corrections under 97 mm. However, the two posture15
failures, 76104 and 76110, had five graded losses of contact during
release. Both initially had a small correction. Their counters saw
78 and 32 ms of unsupported tote time at 500 Hz. Both had 8.34 N of
final support, illustrating the danger of grading just the final pose.
A third start, 76107, lost support entirely for 18 ms without tripping
the slower check. No delivery in either arm achieved continuous support
from the table after opening. Gaps after opening summed to 256 and
1,146 ms respectively, including time still in contact with the hands.

Both arms had 64 missed or extra foot contacts. Median torso and load
RMS jerk were 179.35 and 86.75 m/s³ before filtering. The first command
difference in every pair was at tick 1707. Peak torque reached the
limits, including 288 to 460 ms of left ankle pitch saturation. There
were no over-limit steps, falls or interventions. No gait improvement.

**Decision.** Leave 40 mm out of the default. Use the exact
[table depth candidate](/docs/benchmarks/robot-loop-20261213/depth-comparison.md) named
`toward` in the simulation. Its numeric settings match prior15.
The earlier pickup comparison and independent table placement results
motivate the 445 mm reach and zero setback. A new bundle has its own
revision and digest. No hardware decision follows from this experiment.

## Reproduction

Use the [counter evaluation](/docs/benchmarks/robot-loop-20261213/carry-comparison.md)
with the source above. Recursively merge each record's `config_changes`
into that revision's small tote configuration. Reproduce the archived
rules in the suite's `carry_protocol.json`. Check the recorded digest.
Keep development and reserve separate. Check substep continuity and
grade early contact from the first lift until the first place tick,
or through termination for stops before descent. The 52 unique attempts
consumed 2,471.76 simulated seconds and 3,756.37 summed evaluator
seconds. Runs were concurrent.
