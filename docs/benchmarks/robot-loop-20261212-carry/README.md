# Loaded carry investigation, December 12

This is the additional one-hour investigation authorized after the
[original DEC-188 checkpoint](/docs/benchmarks/robot-loop-20261212/README.md).
The original eight-part goal is still incomplete. Its frozen development and
held-out results have not been changed. These are separately identified,
recorded-state diagnostics on a known development case, not new held-out scores.

## What changed

The official Holosoma interaction retargeter now has an optional bound on selected
contact landmarks. The soft interaction-mesh objective alone allowed approximately
5–6 cm wrist-origin error on the actual Dex/tote geometry; that reference lost its
grasp in physics after 1.2 s. Three object-relative landmarks per wrist constrain
position and orientation, while retaining upstream foot, collision and joint
constraints. Nonlinear FK is checked before accepting a result, with a 10 µm numerical
allowance on the requested landmark bounds. The focused
[retargeter change](https://github.com/amazon-far/holosoma/pull/350)
is based on upstream `caf7fe462e21672b9ef68ed53682c7ec291a2236`, independently of the
native sparse-inference branch. No controller weights, gains, core runtime,
hardware module or live blueprint changed in this investigation.

`demo_retarget_tote.py` is an offline experiment using that installed retargeter,
the actual exported robot/Dex/tote collision geometry and named joints. It uses
the upstream dense `sub3_largebox_003_mj_w_obj.npz` motion as a body/gait prior,
not raw human capture. Both wrist targets come from one intended object pose and
the measured grasp transforms. Rendering metadata is removed from the optimization
XML because the compiled export's UV indices cannot round-trip; unrelated free
objects are frozen there. Physics always uses the unchanged apartment plant.
Body-frame round trips, inputs, frame rates and installation provenance are recorded.

The existing `ToteSubject` can restore an explicitly selected recorded carrying
state and execute a reference through the existing coordinator and Dex driver.
It verifies plant identity and recording ancestry; support calibration stays tied
to the original tabletop, including chained diagnostics. The policy history is
cold and MuJoCo contact warmstart is not restored. The normal activation tick is
completed without applying its default-standing command to the loaded checkpoint;
the first applied body command is the selected clip. This is diagnostic state
provisioning, not a new live activation path or an operator acceptance test.

## Physical evidence

All primary carry comparisons start from the old successful baseline at t=48 s,
already holding the tote in the aisle. They do not repeat or qualify pickup.
The original complete baseline remains available; it carried to the counter and
released, but shuffled and failed the later motion-quality criteria.

| Diagnostic | Result |
| --- | --- |
| Frozen measured pose | Held for 3 s, both grips retained; startup control |
| Soft retarget, corrected startup | Lost bilateral grip after 1.2 s |
| Bounded grasp, source frames 100–225 | Carried 1.262 m; 2/2 steps; lowering phase left tote at z=0.666 m |
| Constant intended carry height, same frames | Carried 1.270 m; 2/2 steps; still sagged to z=0.714 m at the final hold |
| Source lower-body nominal prior, same frames | Carried 1.271 m; 3/2 steps; final source placement posture worsened sag |
| Selected carry: nominal prior, frames 100–200 | Carried 1.127 m; 2/3 steps; both grips retained; tote z=0.816→0.806 m; no fall/drop |

Selected carry lasts 3.98 s including preparation and endpoint hold. Measured
loaded swing clearances are 5.7/7.6 cm and contact-point slip distances are
9.6/9.8 cm. The reference still has an abrupt entry transition (peak joint
reference speed 9.33 rad/s), so this is not yet a qualified teacher.

The step/slip figures above use a separately labelled, post-hoc carrying mask:
both opposing-finger forces ≥1 N and object support force ≤1 N. The frozen grader
also requires clearance above the original tabletop; the tote dips below that
height while remaining airborne. Its original scores remain zero. These
supplemental measurements must not be presented as passing that protocol.

The selected video renders exact recorded physics, not a second simulation.
Local evidence is under `~/.local/state/dimos/learning/20261212-carry/`:
`selected-carry-video/transfer.mp4`, the `artifacts/` recordings, `evals/` runner
records and `retarget-*` attempts. [results.json](/docs/benchmarks/robot-loop-20261212-carry/results.json) retains each
physical diagnostic and its evidence hashes. The selected reference's identity
is in [selected-reference-artifact.json](/docs/benchmarks/robot-loop-20261212-carry/selected-reference-artifact.json).

## Turn and placement remain separate acceptance gates

A measured-grasp continuation derives both wrists rigidly from the tote pose,
raises it for counter clearance, turns, approaches and gates release on support.
It uses the existing `ToteProgram` and world-target API. The first physical test
raised the tote and retained it through most of the turn, then lost bilateral
grip at 18.04 s when forward motion began. The base barely advanced while the
wrist targets moved forward. This is evidence against accepting that sparse
continuation, not a claim that every Global policy or sparse input must fail.

The offline generator also supports a bounded curved root path, preserving the
source articulated gait around its pelvis. Initial curved-path attempts failed
the geometric solve at the first moving-object frame. Constraint ablation used
only for diagnosis isolated grasp/nonpenetration incompatibility; removing foot
sticking, joint limits or the trust region did not resolve it. No relaxed solution
was exported or physically executed. Tighter grasp bounds alone also failed.
Geometric substeps are a subsequent diagnostic, with playback timing unchanged
and foot-sticking tolerance scaled with the subdivision.

Four subdivisions advanced the solve past the original failure but failed again
at source-frame equivalent 105.25. On the reproduced failing state, upstream
collision Jacobians matched central finite differences to within 1.3e-8 across
the 12 closest constrained geometry pairs and all 40 robot configuration
coordinates. No derivative bug was found. The curve's tangent heading requested
an initial object yaw rate of 1.40 rad/s and peak 2.51 rad/s; a quintic heading
profile reduces those to 0.00029 and 1.38 rad/s while preserving the same endpoints.
That is a reference change requiring its own geometric and physical validation.

The smoother heading advanced the solve to source-frame equivalent 139.25 but
did not complete. A separate minimal case then reproduced a limitation of the
new hard landmark constraints: a reachable finite 45-degree rotation is not
necessarily feasible in one linearization. Feasibility restoration fixes that
regression, while the unreachable-contact regression still rejects the output.
The actual curved-tote solve subsequently reached a Clarabel numerical failure
at source frame 110. A further conic-norm restoration experiment also failed and
was not selected; its patch is retained with the research artifacts. The turn
has no accepted output and was not physically executed. These findings do not
establish that the curve is physically impossible or that the policy would fail
to track a valid curved reference.

One attempted evaluation referenced a failed generator's missing output and
exited before physics execution. Preflight now rejects missing motion artifacts;
that failed attempt remains in the evidence. It is not a controller failure.

## Reproduction and packaging limits

The retargeter was installed non-editably from the pushed, exact Git revision.
The complete research environment is pinned in
[retarget-requirements.txt](/docs/benchmarks/robot-loop-20261212-carry/retarget-requirements.txt). From this checkout:

```sh
uv venv --python 3.12 /tmp/tote-retarget
uv pip install --python /tmp/tote-retarget/bin/python \
  -r docs/benchmarks/robot-loop-20261212-carry/retarget-requirements.txt
evidence="$HOME/.local/state/dimos/learning/20261212-carry"
original="$HOME/.local/state/dimos/learning/20261212-contract"
/tmp/tote-retarget/bin/python dimos/robot/unitree/g1/demo_retarget_tote.py \
  --plant "$original/retarget-actual/apartment-plant.zip" \
  --state "$evidence/start-state.npz" \
  --motion "$original/upstream-largebox-with-object.npz" \
  --output /tmp/tote-selected-reference \
  --start 100 --end 200 --grasp-tolerance 0.0002 \
  --hold-carry-height --nominal-gait
```

Run the output through `EvalRunner` with `ToteEnvironment(seed=20,
protocol_path=.../g1_tote_counter_protocol.json)` and
`ToteSubject(candidate=.../counter_carry.json, reference_segment=
ToteReferenceSegment(recording_directory=.../baseline-artifacts/g1-tote-dvthud_r,
start_time=48, motion=.../carry.npz))`. Set `finish_placement=True` only to reproduce
the explicitly experimental continuation. It does not turn a checkpoint trial
into a full-task success.

The input state, exported plant and recordings remain local research artifacts;
the XML export references local meshes. They are not yet a published scene/data
package. The earlier clean-install scene delivery blocker also remains. The
pinned retargeter installation is reproducible; an independently installed
end-to-end teacher is not established by this checkpoint. No new LFS asset was
added. No student training, real deployment, perception or headset validation
was performed in this extension.

## Checks and contribution boundary

The focused DimOS tests pass: 36 checks covering the new checkpoint/provenance
and missing-artifact failures plus existing tote execution/program behavior.
The installed retargeter passes nine contact-bound tests, including a rotated
object frame, finite rigid rotation and explicit infeasibility rejection. Targeted mypy and repository
Ruff checks pass. Mypy also exposed an existing upstream foot-flag annotation
that described a tuple although the implementation and callers use named
dictionaries; [the follow-up](https://github.com/Nabla7/holosoma/commit/70ca800b80e3f805172f4cfe56e1a398eaade5f9)
corrects the annotation without changing behavior.

The final retargeter dependency is
`1ab40f10111077809a05031a4e0745dd349a1a64`; the original selected physical reference
was generated before the restoration follow-up. Earlier scratch attempts retained
their inputs, logs and output hashes but did not snapshot every generator edit.
Current generations save the exact generator source and installation provenance.
Regeneration with the final pinned dependency and committed generator reproduced
every selected reference array exactly; see [reproduction.json](/docs/benchmarks/robot-loop-20261212-carry/reproduction.json).
This was an artifact comparison, not another physical trial.
The focused contribution is [upstream draft PR #350](https://github.com/amazon-far/holosoma/pull/350).

Three older artifact tests reject the editable DimOS checkout during fixture
setup. The safeguard was preserved; these were not counted as passes or bypassed
by weakening the candidate installation contract. The original installed-package
evidence and unresolved scene-delivery issue remain in the earlier report.

This checkpoint does not change `g1_tote_motion.py` or the pre-existing pregrasp
assets in the working tree. The G1 integration branch still carries the older
unmerged stack and is not one merge-ready platform PR. The upstream retargeter
change is separately reviewable; the offline generator and evaluation extension
remain explicitly experimental.
