# Smaller tote and geometry-led grasp, December 12

The provisional tote is 300 × 200 × 150 mm. The user authorized choosing its
size without further measurements. The original 0.85 kg total mass is retained
to isolate geometry; these are approximate assets, not a measured real tote.
The original large-tote scenes, recordings and frozen scores remain unchanged.

## Geometry and grasp

The existing KitchenLiving scene accepts `tote_scale=(0.75, 2/3, 0.75)`.
It resizes all four totes through their USD geometry, preserving the original
15 mm rim width and the stacking-foot section. Finger geometry and actuator
limits are unchanged. COM and inertia use the original mass distribution
scaled to the smaller envelope; preserving the rim is not a calibrated mass
identification. Generated point arrays use the existing hashed USD file
mechanism and are served with the normal scene assets. No core, worker,
transport, renderer or new blueprint was added.

A blind resize made the long-side rim 10 mm wide. The vendor finger geometry
and configured closed command leave about 14 mm modeled clearance, so that rim
cannot be reliably pinched. The selected prototype retains a 15 mm rim. Its
long-side contact centres are y=±92.5 mm and z=144 mm in the tote frame. The
wrist reference includes the measured 41.5 mm mount offset plus a 123 mm finger
contact depth, with a 45-degree downward approach. These are geometric model
values, not identified hardware grasp calibration.

Contact acquisition is required before lifting. The existing wrist feedback
correction runs at lower, carry and place, rather than assuming the issued
reference has been reached. The smaller lift pivot is explicit in the existing
ToteCandidate contract. No separate grasp controller was introduced.

## Results and limits

The selected candidate passed both development seeds (60, 61), then all three
reserved seeds (70, 71, 72), without further candidate changes. Each starts
from a fresh scene, picks up the tote, lifts, translates it at least 15 cm,
places it back on the table and releases. All five have zero falls and drops.
See results.json, candidate-03.json and protocol.json for the exact conditions.
This qualifies this narrow simulator-truth check, not walking to the counter,
turning, perception, real hardware, or a full task teacher.

The preceding contact-corrected candidate acquired and lifted but stopped
short of the transfer target. An earlier root-scale attempt used incorrectly
positioned nested primitive colliders; it is retained as rejected geometry.
Explicit leaf transforms correct that asset description without modifying
MuJoCo or dimOS core. Scene resizing is idempotent through normal CLI parsing
and module construction; a regression caught and prevented double scaling.
An old protocol cannot silently run a different tote scale: the environment
requires the geometry to be declared in a new protocol.

The focused scene, tote-program, evaluation-agent and evaluation-environment
suite passes 29 tests. Targeted mypy passes for the four modified source files.
The checks cover resized bounds and retained sections, repeat validation,
mass properties, rigid grasp transforms, and rejection of changed geometry
under an old protocol. These regressions complement the physical trials;
they do not establish browser or hardware acceptance.

scene-check.json checks compiled collision and USD bounds for all four totes,
retained mass, a stable stack at the new 141 mm nominal pitch, and skeleton
USD validity. contact-audit.json reconstructs every 50 Hz state of the selected
development recording and finds no shoulder/elbow/wrist/palm contacts. This
is not continuous collision certification or reconstruction of solved forces.

The demonstration video renders exact recorded physics at original speed:
`~/.local/state/dimos/learning/20261212-small-totes/video/transfer.mp4`.
Raw recordings, logs, failed attempts and command scripts remain in that state
directory. The original cached scene distribution and temporary native binary
installation limitations documented in the preceding report still apply.
No new LFS asset is added, and clean installation is not claimed here.

## Live configuration

The existing `unitree-g1-sonic-wbc` blueprint was restarted with its previous
backend=mujoco, policy=holosoma_global_mocap, scene=kitchen_living and
localization=truth choices, plus:

```text
--kitchenliving.main-spawn=tote_approach
--kitchenliving.tote-scale=[0.75,0.6666666666666666,0.75]
```

Run `20261212-224338-bc59-unitree-g1-sonic-wbc` started successfully. Backend
observation confirms upright hold, zero drive and no fault. Two fresh frames
were received from each of the head and wrist cameras (live-cameras.json).
Browser/headset controls and autonomous live grasp execution were not retested;
the passing grasp trials use the existing isolated EvalRunner/ToteSubject.
The short-transfer candidate is kept with benchmark evidence rather than
advertised as a qualified live skill or counter-transfer teacher.
