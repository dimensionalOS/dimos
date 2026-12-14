# Which movement changed the counter delivery?

On the dimOS G1 branch at `0eb545268f`, the shared pickup is different
from the one in the [earlier carry comparison](/docs/benchmarks/robot-loop-20261213/carry-comparison.md).
These paired development tests separate the pickup from the walk. None
of these scores estimates success on new scenes. Each row uses seeds
1126, 1127, 1252 and 1257 exactly once. The last two are retired cases
from the earlier study. The input is privileged simulator state.

## Change only the loaded walk

The [receipts](/docs/benchmarks/robot-loop-20261213/pickup-evidence.json)
contain the frozen protocol, archive changes, per-trial diagnostics and
hashes. Use the same plant and evaluation as before. A strict pass requires
a full workflow pass, zero unsupported time from lift onward at 500 Hz and
no gap longer than 40 ms in the two opposing pinches before support.
Report all support interruptions from release as well. A complete program
can fail the workflow grade.

| Motion | Workflow | Strict | Missed + extra | Torso jerk | Load jerk | Worst foot |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Current | 1 | 0 | 23 | 179 / 71 | 89 / 55 | 257 |
| Preview from the same landings | 1 | 0 | 26 | 189 / 72 | 96 / 60 | 245 |
| Shorter stride | 0 | 0 | 26 | 166 / 66 | 87 / 56 | 257 |
| Shorter stride with preview and two specified landings | 0 | 0 | 16 | 148 / 63 | 82 / 54 | 241 |
| Same, 480 ms cadence and 20% double support | 0 | 0 | 8 | 155 / 65 | 89 / 59 | 260 |

The counts sum over all four starts. Jerk is the median raw and low-pass
RMS in m/s³. The final column is the median across starts of the larger
of the feet's accumulated loaded slip distances in mm. One timestep is
20 ms. All gait changes first affected a command during the walk, at
23.60 s or 24.68 s. They preserved identical earlier commands and robot
positions. The lower jerk in the last two rows came with worse delivery.
No alternative qualified under the predeclared rule. The reserve was unused.

## Change only the pickup

| Reach | Heel setback | Workflow | Strict | Missed + extra | Worst foot |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 450 mm | 16 mm | 1 | 0 | 23 | 257 |
| 450 mm | 0 mm | 0 | 0 | 25 | 264 |
| 445 mm | 16 mm | 0 | 0 | 23 | 282 |
| 445 mm | 0 mm | 3 | 3 | 27 | 215 |

The first row is the same control recording in each table. On 1126 the
first command difference was at 5.50 s during approach. Joint and free
body positions diverged 20 ms later. The first object pose difference was
at 18.84 s during closure. Restoring both values reproduced the earlier
commands, references, robot and tote positions at all 2,462 ticks on each
of the four starts. On 1257 this also reproduced the failure. The robot
finished the sequence but the tote lost support in three 2 ms intervals.

All 32 trials used the same scene, physics, placement logic, checkpoint and
500 Hz diagnostics. No falls or manual intervention occurred. The sessions
account for 1,402.74 simulated seconds and 2,234.14 evaluator seconds,
with some concurrent evaluations. One pickup has to serve multiple
destinations. It also needs testing on the measured table, including
the far edge, before selecting a default.

## Reproduction

Use the [carry setup](/docs/benchmarks/robot-loop-20261213/carry-comparison.md#reproduction)
at the exact `source` revision in the receipts, with the two recorded
protocols in separate working folders. Each folder needs a copy of
`counter_delivery.py` and a `carry_protocol.json` containing the
corresponding `rules` object encoded with `json.dumps(rules, indent=2)`
and a trailing newline. Check the SHA-256 before evaluation. Start with
the `reference` file from that revision for every arm. Recursively merge
its `config_changes` object into that JSON, replacing arrays in full.
Use an empty object to enable preview with its defaults. Package each
configuration with the same wheel, source revision and lock. Give each
session the budget in its protocol and evaluate candidate 1 on the
development split only. Preserve all trials. Use the original release
definition and the individual samples in the recorded substep streams
to check the summary. Do not retry failed seeds or treat them as new tests.


[The three-depth study](/docs/benchmarks/robot-loop-20261213/depth-comparison.md)
tests the restored pickup and a turn toward the selected spot using a
table reconstructed from video.


[The reserve comparison](/docs/benchmarks/robot-loop-20261213/stance-comparison.md)
checks the restored pickup and six more changes to the walk. All six
stops with the restored pickup on the reserve occurred before descent.
