# Physical manipulation evaluation

A final object pose cannot establish that the robot grasped, carried or released
it. Use solved physics observations to grade those events independently from a
candidate's stage labels. The helpers here are pure observers and graders; they
do not reset a scene, command hardware or change a controller.

## Released placement

[`placement.py`](/packages/app/python/dimos/evals/environments/lib/placement.py) provides
`PlacementObserver`, `PlacementSample`, `PlacementLimits` and `settled_placement`.
Declare the object body, support body and every robot root. Their subtrees must
be disjoint. The world body means static world geometry, not all its descendants.
The observer measures object pose relative to the named support, world linear and
angular speed, gravity-opposing support force and any remaining robot contact.

Call `sample(data)` on solved simulation state throughout the task and append
each sample to a mem2 stream named `placement`, using simulation time. Give the
recording to the eval environment as its `recording` artifact. The
`settled_placement(limits)` callable then works as an ordinary `EvalCase.grade`.
The final uninterrupted interval must satisfy all pose, speed, support and
release limits. Missing samples, duplicate/reset clocks, gaps, nonfinite values
and invalid quaternions cannot turn a stopped recording into success.

`scorers.stacked_on` remains a final-pose proxy. It deliberately does not assert
support contact, release, settling or the preceding manipulation sequence.

## Grasp, lift, carry and release

[`tote.py`](/packages/app/python/dimos/evals/environments/lib/tote.py#L214) adds `ToteObserver` and
`grade_tote` for a rigid tote held by two opposed-finger grippers. Capture the
initial support height once after the object settles. The observer computes the
lowest point of the actual mesh or box collision geometry, so rocking a tote
cannot pass a lift criterion merely because its origin moved upward. It sums
contact force per finger and uses the weaker opposing finger for each hand;
palm contact alone does not establish a bilateral grasp.

The grader requires ordered, sustained bilateral grasp and unsupported
clearance, followed by transport while supported by the hands and a released,
stable final placement. It reports each milestone, falls, airborne loss of robot
contact, maximum clearance and maximum supported horizontal transport. A later
good final pose does not erase an earlier fall or drop. Invalid thresholds are
rejected before evaluating samples.

This observer supports rigid mesh and box object collision geoms, with the
object's collision geometry attached directly to its declared body. Finger
contacts must belong to the named finger bodies. Use a fixed support frame for
the task's initial position and destination; the recorded initial position is
expressed in the same support-relative frame as placement samples. Declare the
pelvis-height cutoff in the model's gravity-aligned world frame. This specific
two-hand predicate is not a generic grasp judge for suction, hooks or one-hand
manipulation.

## Evidence and optimization boundaries

Record the observations during the original dynamics step alongside commands,
full simulator state, scene/model hashes, candidate version, seed and controller
identity. Replaying only positions can reproduce visual motion but cannot
reconstruct the original solved contact forces. Preserve failed attempts and
distinguish measured task failure from evaluator infrastructure errors.

Keep thresholds, reset conditions and reserved cases outside the candidate's
optimization scope. Changing collision geometry, contact friction, mass or gains
is a different experiment; report property challenges separately from the frozen
acceptance score. Simulator truth may grade a trial without being available to
its policy, but truth-fed execution must be labelled explicitly. Neither these
graders nor a successful isolated trial establish perception, live operator
control, hardware safety or sim-to-real transfer.
