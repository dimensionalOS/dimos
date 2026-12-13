# Moving the pickup back recovered some counter deliveries

The [earlier paired study](/docs/benchmarks/robot-loop-20261213/pickup-comparison.md) isolated
the approach. Here we rechecked the recovered pickup under six walking changes
and reserved ten new challenges for the candidates selected on development.
Both comparisons use the existing Session, the G1 wheel at `0eb545268f`,
Holosoma GlobalMocap and simulator truth. Keep the 120 mm wrist correction
bound, object goal, stance limits and scoring fixed. Neither placement nor
gait is ready for hardware.

## Development

[All 32 trials and frozen protocol 13](/docs/benchmarks/robot-loop-20261213/stance-development.json)
include the candidate changes relative to the small tote configuration at
that revision. All rows used the same four development starts as before.
The only change between match and aligned is the pickup, from 450 mm reach
and 16 mm setback to 445 mm and zero setback. All following rows share the
aligned pickup. The named ankle targets are reference inputs, not measured landings.

| Candidate | Delivered | Strict | Missed + extra | Torso RMS | Tote RMS | Worse foot |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| match | 1 | 0 | 23 | 179 / 71 | 89 / 55 | 257 |
| aligned | 3 | 3 | 27 | 179 / 70 | 86 / 50 | 215 |
| stride | 1 | 0 | 19 | 158 / 66 | 86 / 57 | 244 |
| trail | 0 | 0 | 9 | 145 / 58 | 82 / 54 | 213 |
| cadence | 0 | 0 | 9 | 151 / 64 | 86 / 57 | 233 |
| steady | 0 | 0 | 11 | 149 / 63 | 83 / 54 | 240 |
| balance | 2 | 1 | 15 | 142 / 61 | 77 / 49 | 232 |
| taper | 0 | 0 | 16 | 157 / 65 | 86 / 57 | 262 |

RMS columns give median measured jerk, raw and filtered, in m/s³. The
last column gives median cumulative slip on the worse foot in mm. Contact
errors are totals. The lower support preview height in balance reduced
turn jerk but lost a delivery and two strict passes versus aligned. No
gait change qualified. The grade counted three drops across development,
one each on aligned, stride and trail. No falls or human interventions.

## New paired starts

[The two frozen sessions](/docs/benchmarks/robot-loop-20261213/stance-reserve.json)
include their development receipts again for context. Matching scene, plant
and initial-state hashes were checked for every pair. Seeds 52831 through
52840 are now retired.

| Reserve | Delivered | Strict | Early support | Walk records | Missed + extra | Torso RMS | Tote RMS | Worse foot |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| match | 1/10 | 0 | 8 | 9 | 54 | 181 / 70 | 88 / 54 | 235 |
| aligned | 4/10 | 0 | 4 | 10 | 69 | 175 / 69 | 88 / 53 | 234 |

One match start never entered the walk. Motion statistics use recorded
walks only, so they cannot establish a gait improvement. All five completed
transfers passed the 50 Hz check and failed the stricter 500 Hz check.
The tote lost contact with both the robot and support for 2 ms on four
deliveries and four times for 2 ms on the fifth. The strict check also
rejects an opposing pinch gap over 40 ms before first support. The
longest on those five was 38 ms. No drops on the reserve.

All six aligned stops were at the transition into descent. The measured
tote was within 17 mm horizontally of the desired touchdown. The right
wrist already carried a 49 to 56 mm backward correction along Y. Combining
it with the requested descent compensation would require a total wrist
offset of about 122 to 133 mm. Reconstruct this from the final carry
reference minus its physical wrist goal, adding the measured remaining
XY error minus the actual drop times the configured drift per metre.
The program declined to issue this motion. Keeping the same limit and
spending less of the correction range before descent is the next test.

## Reproduction and cost

Use [the counter evaluation](/docs/benchmarks/robot-loop-20261213/carry-comparison.md)
with the source revision above. The suite reads the embedded protocol
as `carry_protocol.json`. Merge each candidate's recorded changes into
the baseline, seal with the same revision and lock, and evaluate each
session once per development seed. Freeze only match and aligned before
evaluating the reserved starts. Keep 50 Hz and substep checks separate.
The 52 unique trials covered 2,316.56 simulated seconds and used 3,660.10
summed evaluator seconds with concurrent sessions. No measured joint effort
limit overruns. Torques reached limits. The independent
[table depth experiment](/docs/benchmarks/robot-loop-20261213/depth-comparison.md)
also uses the restored pickup but has different destinations and timing.
