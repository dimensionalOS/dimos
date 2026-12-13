# Contextual actions in Spatial Desktop

Updated December 14, 2026. **Simulation prototype.** DimOS
`pim/feat/g1-tote-learning-loop` at `bdc95f4fc6` and Spatial Desktop
`pim/feat/contextual-actions` at `7b70a03`. The December 13 results
used DimOS `54f45864fa` and Spatial Desktop `7c6bdc2` unless noted.
Reproduction requires the kitchen
[scene archive](/dimos/simulation/scenes/kitchen_living/README.md),
the G1 models and the sparse GlobalMocap checkpoint. This tests live
operation with simulator truth. Keep the hardware backend out of this check.

Start with [Clear the table](#clear-the-table) for two trips across the
aisle, or [drive with a single tin](#driving-after-a-single-pickup).

## Walking with a tote and switching objects

Use the same [simulation and operator bundle](#two-work-areas-in-one-room).
Face a tote at a reviewed table edge, line up if needed, and confirm
**Pick up**. Wait for the measured bilateral lift. You have two choices.

- From the original stance, choose the reviewed table return or, for the
  centre sand pickup, **Carry to counter**. That route still asks for a
  separate placement decision.
- For manual steering, back away with **S** before turning. **Q** and
  **E** sidestep. Moving the stick or pressing a drive key keeps the
  original program monitoring both rims. Walking expires the fixed route
  and return targets. Stop with the whole tote over a clear support and
  confirm **Place here** with **X**. This binds one point and heading.
  A delayed click cannot select a new spot. There is no automatic release.

**After a drop**, stop driving while the load settles. **Grip unconfirmed**
means the hands may still be touching it. Once the menu reports **Grip lost**,
walk clear of the tote and face the cans at the long edge of the table.
Select a can. If **Line up** appears, press **X**, wait for the stance
check and press **X** again on **Pick up**. A can already in reach needs
only the pickup confirmation. Leave the tote on the floor.

The operator and agent see the same evidence. The pickup receipt records
a completed lift. Possession separately reports both hands and the weaker
opposed grip. A later interruption blocks dependent steps. Stable world
support of at least 6 N, no robot contact, linear speed at most 2 cm/s
and angular speed at most 0.1 rad/s for 0.45 s retire an interrupted tote
grasp. A capture gap over 40 ms resets that interval. The tote can still
obstruct a step. An unrelated clear object can be selected again. Floor
pickup remains unavailable.

### Recovery and carry evidence

The old wheel (`c0c421314e`, run `8a54`) treated walking as a takeover,
cancelled the verified pickup and stayed interrupted. With the tote on its
side, 92 captured observations showed zero robot contact, 7.06 to 10.13 N
of support and at most 5.6 mm/s of motion. The original code offered no
action. On `059dc69c94` the same observations restored both tin line-ups
after 0.46 s. Evaluating each proposed stance enabled its own pickup.

These installed trials used the existing Spatial Desktop arm, keyboard,
stick and gripper handlers from Node through the WebRTC gateway. They did
not exercise a headset. The policy used real contact dynamics in MuJoCo,
without attaching objects or resetting poses during a trial.

- Run `a896` at `a875e5b445` placed Tin 1, walked around the table,
  lifted the sand tote and kept both grips through a reverse and a 1.5 m
  sidestep. Opening both grippers deliberately reproduced a drop. The
  same pickup stayed successful and possession changed to lost. After
  walking around the floor tote both tin line-ups returned. Two stance
  attempts missed by 4 and 5 mm and two reaches stopped above the rim.
  After repositioning, Tin 2 cleared the table by 55 mm with 14.2 N grip.
  The outward path was blocked by Tin 1. Placing Tin 2 back at its original
  spot finished with zero grip and 1.9 N support in the same session.
- In `1ef7` a short manual sidestep and **Place here** left the sand tote
  about 3 mm from its table marker. In `d558` the right grip failed
  during alignment over the counter. The tote settled there and **Back
  away** succeeded. This was a failed placement.
- Revision `75bda886b7` allows one measured stance correction with both
  hands folded. It checks the original entry band again. It also centres
  the open gripper after approaching from either side. Two isolated
  walking trials had stopped on a palm strike and shallow fingertips.
  Repeating them lifted Tin 2 by 64 and 52 mm. In another trial a return
  to the original spot exceeded 12 N of support and stopped. The load
  limit remains active.

### Choosing the operator bundle

The earlier `near45` recipe and the subsequent `toward` recipe use different
pickup steps. Two isolated returns with `near45` dropped the tote before
the counter alignment began. Repeating each route with `toward` finished
within 6 mm of the selected point. Both kept the same physics, model,
commands, feedback checks and clear counter.

For the first start, changing only the pickup steps to 445 mm reach and
zero heel setback while keeping the 45 mm alignment height also finished
within 5 mm. The corresponding `near45` start used 450 mm and 16 mm.
The two pickup settings were tested as a pair. This agrees with the
[earlier comparison](/docs/benchmarks/robot-loop-20261213/pickup-comparison.md) on scripted movement. The
launch command below now seals the wheel's default `rim_20u5a45` parameters.
Rebuild a sealed bundle for the matching controller revision. Its contract
includes the controller source hashes.

In installed run `20261213-201804-a824` with `75bda886b7`, the same
operator inputs used in `d558` placed the tote 5.4 mm from the selected
counter target with 8.3 N support and no grip. The next **Step back**
was blocked because it still checked the scripted point, 48 mm away
in X. The retreat now checks the confirmed spot and withdraws in front
of it. An interrupted placement retains the separate recovery check.

Run `20261213-202125-19cd` on `a744671b38` repeated the counter drive and
placed the tote 3.4 mm from the selected point. Both hands released
and the counter supplied 8.3 N. **Step back** completed and the tote
stayed at that point. This verifies the selected destination through
withdrawal.

Run `20261213-202317-0bb8` exercised the full return walk on this
revision. Tin 1 was placed. The tote was deliberately dropped after a
1.56 m sidestep. The interruption cleared 1.18 s after takeover, counting
the fall and bounce. Both cans offered **Line up** again. The right
hand approached Tin 2 and stopped 12 mm off centre before closing.
A 62-frame sample showed one pad resting on the can with 1.24 to 1.25 N
and no opposing contact. Tin 1 blocked a sideways slide. Using the same
slide check for a vertical withdrawal incorrectly blocked recovery too.

The follow-up at `8244eeec12` checks the open hand's withdrawal volume. A
near miss on an upright tin can get one small correction with the
fingers open. A second reading must meet the original entry checks.
If a supported can still touches the open hand after a stop, choose
**Release and reset** when offered. This opens the fingers, lifts the
hand clear and returns the robot to a standing pose. It preserves the
scene. Check the next **Line up** before trying again.

In isolated MuJoCo trials, a deliberately offset approach went from
11.4 mm off centre to 2.2 mm and lifted the tin 54 mm. Two forced stops
tested recovery itself. The hand cleared the rim and returned to rest.
Two separate returns to the pickup spot exceeded 12 N at touchdown
before this revision. Both finished after splitting the last part of
the right-hand descent into a slower stage. The load limit is unchanged.

### Continuous switch between objects

Installed run `20261213-203525-6344` used `8244eeec12`, Spatial Desktop
`7c6bdc2` and the sealed `toward` pickup. Tin 1 lifted 55 mm and
settled in the outward spot. The robot walked around the table and
lifted the sand tote with both hands. The weaker grip measured
17.9 N after a reverse and a 1.54 m sidestep. I then opened both hands
to force the drop. The pickup kept its original ID and success. The
menu returned to ready 2.71 s after takeover, including the fall and
bounce. The tote stayed on the floor at (−0.030, 1.416).

Both line-ups returned after walking back. **Line up** for Tin 2
reported a 1.1 mm miss on the last weight transfer. Within 0.2 s,
without another command, the robot was in reach. A new **Pick up**
lifted Tin 2 by 52 mm with 15.0 N grip. **Place** at the pickup spot
ended with 1.9 N support and no grip. The scene ran continuously.

At `059dc69c94`, a corrected stance still just outside the band gets
one last check at 1.4 s after the target. An aligned stance can finish at 0.85 s.
The target stays fixed. The same test that accepts a late weight
transfer still rejects a persistent 1.1 mm miss.

Run `20261213-204006-ceb4` used the installed wheel at `059dc69c94`
and operator bundle
`7a21c815f2f3fd9e9e39e2959b0e5c8ce26f6232a171e7754a52a130b024a7b7`.
After placing Tin 1, the robot picked the sand tote and kept both
grips through reverse and sidestep. Opening both hands put the tote
on its side. A separate 15-frame sample measured 87.7° of tilt and
only world contacts. The menu returned to ready 2.21 s after takeover.
After the return walk, both tins offered **Line up**. The first
line-up on Tin 2 succeeded. The right hand then lifted it 53 mm with
12.9 N of grip, with a new pickup ID and zero table support.

The subsequent **Place** back at the pickup spot stopped on the rim.
In 62 frames the right gripper base pressed with 0.79 to 0.80 N,
one finger with 1.18 N and the table with 2.58 N. The opposing grip
had fallen to zero. The hand was still touching the can. This was
a failed placement.

At `75961b6a7e` the right hand checks both ends of the usable pad
before closing on an upright tin. After the table takes the load
at the original spot it backs off 6 mm along the tool axis while
opening. A 7 mm deeper reach in isolated physics reproduced the base
contact on release. The correction moved the projected pinch from
149 to 157 mm along the tool. The can cleared the table by 56 mm
and returned with zero grip and 1.9 N support. The nominal and 5 mm
offset cases also passed. With a 9 mm offset the base already grazed
the rim at entry and the contact stop still fired. Withdrawal stays
blocked when other parts of the robot press on a tin. The menu now
reports that force.

Installed run `20261213-205034-d9ef` used `75961b6a7e` with
Spatial Desktop `7c6bdc2` and the sealed `toward` bundle
`bcd43812a0c7fec16fe4a5434aabe952db3984215c8782c7c27672f0b5feadf9`.
Tin 1 cleared 55 mm and settled at its outward spot. After the walk
around the table, the G1 lifted the sand tote, backed up 0.42 m and
sidestepped 1.55 m. The weaker grip measured 15.9 N after the sidestep.
Opening both hands caused a deliberate drop. After 2.59 s, including
the fall and bounce, the grip changed from unconfirmed to lost.
The tote stayed on the floor at (−0.074, 1.409).

Both **Line up** offers returned. Two consecutive attempts aligned
the feet and stopped the right pad 112 and 113 mm above the can.
It overshot in depth by 31 and 29 mm. Backing up 16 cm with **S**
made **Pick up** available directly. Tin 2 cleared 56 mm with 13.2 N
of grip, then returned to within 5.5 mm of its original location
with zero grip and 1.9 N support. Tin 1 and the dropped tote stayed
in place through those attempts. There was no scene reset.

In `1b317b239b` either open hand can make one correction from above
an upright tin. It needs a stationary tin on the table and a high,
unloaded wrist. The feet stay planted. Travel is bounded to 22 mm.
The next observation must pass the entry check. The right gripper
keeps the measured offset on descent and checks pinch depth again.

Four isolated MuJoCo trials shifted the right reach by 22 to 26 mm in
depth and 3 mm sideways. Three maintained the shift during descent
and one removed it. Previously three stopped above the can and one
hit the rim. All four corrected, lifted 55 to 56 mm and put the can
back with 1.9 N of support. One evaluation process crashed in the
ONNX Runtime telemetry thread during shutdown after writing its
trajectory. Its independent rerun exited cleanly and produced a
byte-identical trajectory.

Run `20261213-205704-1846` used DimOS `1b317b239b` and Spatial Desktop
`7c6bdc2`. The wheel SHA-256 was
`f427b69b4fc933672d07a54aa6ca622545dd39355079460d38f7beb95d7f0d02`
and the sealed operator bundle SHA-256 was
`c44fb045815fa8c564a9b0c805c1b050953e1a7c341262afaf9756f6a78c936f`.

The operator placed Tin 1 outward, walked around the sorting table
and confirmed a two-handed lift of the sand tote. After backing up
and sidestepping 1.55 m the weaker grip measured 18.1 N. Opening both
hands put the tote on its side. The menu returned 2.42 s after takeover,
including the fall. A separate 15-frame capture measured 87.7° tilt
and only world contacts. The tote remained at (−0.058, 1.358).

After the return walk both cans offered **Line up**. The first
line-up and the first pickup on Tin 2 succeeded. The right hand
lifted it 53 mm with 13.9 N grip and no contact with the table.
The return to the pickup spot finished 6.4 mm from the original point
with zero grip and 1.9 N of support. Tin 1 stayed in place and the
floor tote shifted 0.3 mm. The tote retained its successful lift ID
through the drop. Tin 2 got a new pickup ID. All selected actions
completed on the first attempt without a scene reset. The right
hand was already within the entry band in this run. The separate
offset trials exercised the correction itself.

The final build also replayed three captures from earlier sessions.
Both cans offered **Line up** 0.46 s into the original floor trace.
One open finger resting against the can allowed **Release and reset**
at 0.48 s. The base touching the rim kept recovery blocked and showed
0.8 N outside the fingers. The focused Python suite passed 621 tests.
The separately selected encoder check also passed against the
compiled G1 and Dex1-1 body. Spatial Desktop passed 272 tests. These runs
used simulator truth and the Desktop input modules over WebRTC from
Node. This test did not cover browser rendering, headset input or
hardware.

## Build a routine from observed objects

Use the [packaged kitchen command](#two-work-areas-in-one-room) below
with `--kitchenliving.main-spawn=tin_approach`. It starts the existing
blueprint facing the two tins. The selected policy is Holosoma
GlobalMocap. The blueprint name still contains SONIC. Recording is off.

1. In **Control → Routines → Objects**, compare the two tins with the two
   totes. A marker identifies a measured object. The provider checks
   stance, reach and support before offering an action. Focusing a
   distant tote explains what needs to change. The cup, fruit and other
   scenery have no manipulation provider here.
2. With controls disarmed, open **Build → For each · Tins in strip**.
   Choose **Pick**, then **Place → Outward**. Tap Pick to inspect the hand
   used for each item. Name the routine **Spread tins** and save. Another
   way to build the same loop is to select a tin and its placement in
   the room and choose **Repeat for each**. Check the selection before saving.
3. Open **Saved → Review**. At the default spawn the pairs should be
   Tin 1 with Right spot and Tin 2 with Left spot. Arm in Control and
   choose **Run once**. Keep the tab visible and Control open.
   **Results** shows each observed step. A stop leaves later steps
   unexecuted. Inspect the recovery offered by the controller. After
   recovery, review the current group again before requesting a new run.
4. On completion, both tins should be outside the starting strip. The
   group now has zero matches. The saved definition remains under
   **Other routines** until the group is available again.

### What changed in the operator walk

The G1 still uses Holosoma GlobalMocap. DimOS generates the stepping and
grasp references. A direction change can arrive while a foot is airborne.
Preserve the planted foot, bound the next swing from the measured stance,
and carry the last step through braking. Stopping while holding something
also requires the load to settle. A zero command alone cannot confirm
arrival. During the turn each tin stays near its grip. The right hand
rises for the high worktop after clearing the turn.

These are matched development replays of the same operator inputs in the
kitchen. The earlier reference was `54f45864fa`. The updated reference was
`c0f913ff9b`. The tracker, ground contacts, physics and motor gains were
unchanged. A clear step spends at least 80 ms unloaded and clears 15 mm.
Slip sums the two feet's contact travel, including pivot rotation.

| Empty hands | Earlier | Updated |
| --- | ---: | ---: |
| Clear steps over eight recordings | 96 / 138 | 116 / 129 |
| Mean slip per recording | 269 mm | 150 mm |
| Mean of per-recording torso jerk RMS at 8 Hz low-pass | 49.2 m/s³ | 38.4 m/s³ |
| Total time with both foot forces below 10 N | 112 ms | 0 ms |
| Clear steps in reverse | 5 / 12 | 10 / 10 |
| Peak torso jerk during a side step | 411 m/s³ | 443 m/s³ |

The greatest changes were on reversals and short inputs. Straight ahead,
both versions cleared every step. The new walk cleared more steps on the
spot but slid 96 mm during a pivot, up from 90 mm. Low swings under load
and abrupt side steps still merit inspection. For a repeatable comparison
with known actuator latency, use the [kitchen suite](/docs/usage/g1-tracker-evaluation.md).
It grades the steps, the grasp and the two final supports independently.
Replay the measured poses when judging how the walking looks.

#### Sidestepping and braking

The sideways speed limit is now 0.15 m/s, down from 0.20 m/s. On the
single Q recording the robot travels less far. The leading foot sets up
the stop and the trailing foot needs to lift. When reversing from an
already wide stance, limit the next step from the measured planted foot.
This keeps the ankles from spreading farther apart on a quick reversal.

In the kitchen suite at `c0f913ff9b`, `--tags sidestep` tests Q for
4 s, a 1 s pause, E for 4 s, then another 1 s pause. The comparison
is against `d79c47bfd2`. A gap counts time with both foot forces below
10 N. The final runs each cleared 16/16 swings.

| Actuator delay | Earlier gap | Updated gap | Earlier peak on one foot | Updated peak |
| --- | ---: | ---: | ---: | ---: |
| 0 ms | 0 ms | 0 ms | 536 N | 529 N |
| 16 ms | 52 ms | 0 ms | 1,178 N | 601 N |
| 18 ms | 120 ms | 0 ms | 1,290 N | 633 N |

In 80 additional development traces, one sudden reversal and one mixed
joystick input each had a single 2 ms sample below that force threshold.
A turn holding a tin in the left hand can still drag the right foot.
A successful task alone is insufficient to judge the gait.

#### Viewing motion in Spatial Desktop

In **Layers → Room motion**, choose **Latest** to inspect received
poses or **Smooth** to interpolate between samples at a 32 ms delay.
Room defaults to Smooth. The other model views, including XR, default to
Latest. This choice affects drawing only. The physical measurements above
come from simulation, independent of the display option. Check grasp
timing against recorded contacts and timestamps.

### What the tote bundle controls

The packaged small tote grip moves 20 mm farther along the two tool axes.
The open approach is 5 mm higher. In the scripted delivery the torso
advances 45 mm at hover. On a manual placement over the matching counter
the first descent uses the existing drift calibration. The operator's
marker stays fixed. The controller measures the tote again at hover before
continuing. A different surface or a heading outside the calibrated range
does not get this correction.

On the two development starts, the longest loss of bilateral pinch was
16 ms with this grip and 40 ms with the earlier one. Both programs finished
both scripted deliveries. The longer of the two foot slip distances rose
from 199 to 240 mm on one start and from 222 to 231 mm on the other.
These are development comparisons in simulation. No held-out result or
physical transfer is implied.

### Clear the table

Start from the same **tin_approach** spawn. The simulation currently
exposes two tins on the table. The other props are outside this routine.
An empty group means that no measured tin matches the selection.

1. Open **Control → Routines → Build** with drive disarmed. Select
   **For each · Tins on table**. This selection uses measured support at
   the table. **Tins in strip** only covers the narrow starting strip.
2. Select **Pick**, then **Place** and the kitchen counter. The provider
   adds the approach and the loaded crossing. Check that the editor shows
   **Approach → Pick → Navigate → Place**. The first step also covers
   coming back from the counter for the next tin.
3. Save as **Clear table**. From **Saved**, review both groups of four
   steps. Expand **How the robot will do it** to inspect the hands and
   the route. If a member is blocked or changes, review the current
   objects again. An agent must confirm the same resolved list.
4. Arm in **Control**, choose **Run once**, and keep Control open.
   After each crossing, the controller checks the actual counter patch
   and waits for the load to settle before starting placement. An
   interruption can leave an object in hand. Check the current grip and
   available actions before taking over.
5. Check that both tins are supported on the counter, the fingers are
   clear and the saved routine has no remaining matches. To verify both
   the approach and return in the stepped simulator, run the
   [kitchen evaluation](/docs/usage/g1-tracker-evaluation.md).

This is a reviewed route through the open aisle in the kitchen. Keep
the path clear. A tin on its side, a blocked patch or an obstacle may
prevent a crossing. There is no general obstacle planner here.

#### Installed regression checks

At `d79c47bfd2` the installed wheel passed all 11 kitchen cases. The
registered delays are in milliseconds from sensing through simulated
actuation. Each Clear table run includes two trips carrying a tin and
one empty return.

| Delay | Duration | Steps meeting clearance | Peak per-foot force | Simultaneous heel pitch |
| --- | ---: | ---: | ---: | ---: |
| 0 ms | 175.52 s | 79/101 | 669 N | 0.17° |
| 4 ms | 174.78 s | 84/106 | 628 N | 0.14° |
| 16 ms | 182.50 s | 91/114 | 566 N | 0.10° |

In an earlier 16 ms run, the second pickup stopped with one open finger
brushing the rim. The controller now allows one horizontal correction
while the tin stays supported and the jaws stay open. It must observe
clearance again before lowering. If a run stops, check the last action,
stage and contact detail in the evaluation issues.

#### Through Spatial Desktop and the agent skill

The installed kitchen also completed the routine through the app and
through the public agent skill on separate simulation starts. The app
test used Node with a canvas, the existing controls and routine panels,
and the Desktop WebRTC gateway. It activated the Arm, Saved, Review and
Run once controls. It did not test a browser compositor or headset.

| Entry point | Confirmed actions | Minimum grip over each crossing | Final distance between tin centres |
| --- | ---: | ---: | ---: |
| Spatial Desktop, run `4f0a` | 8/8 | 15.2 N right, 12.8 N left | 246 mm |
| Registered agent skill, run `d09f` | 8/8 | 15.4 N right, 16.2 N left | 199 mm |

An incomplete list of targets failed before any motion. The skill check
called the registered method directly, without a language model. Both
runs left two upright tins supported on the counter with no robot contact.
The next review found no matching tins. These are measurements from the
contact stream at about 48 Hz. The separate stepped evaluation samples
ground reaction at 500 Hz.

On a third start (`92a9`) the operator input path took the sand tote
around the table and placed it within 9 mm of the selected point. Both
grippers cleared. The final support was 8.3 N. A transient support peak
of 34.4 N during release merits further testing.

### Driving after a single pickup

In the GlobalMocap kitchen simulation, arm in **Control**, select a tin
and press **X**. Wait for **Pick** to finish before driving. The two
original spots remain available until you walk.

- To try a short carry with Tin 1 on the right, hold **E** to sidestep right
  for about two seconds. Use **Q** to sidestep left with Tin 2.
  Release the key, check the marker and press **X** on **Place here**.
- To try the counter with Tin 1, back away with **S**, turn
  around with **A** or **D**, then use **W** to bring the tin over the
  clear section to the right of the sink. Release drive and check the
  offered surface before pressing **X**. Keep the route clear yourself.
- The operator controls the walk. The provider checks the support patch
  beneath the tin. It rejects the aisle, the edges and occupied spots.
  A late selection cannot silently follow the hand to another patch.
  Saved stationary placements still refer to the original table.

The same execution monitors opposing finger contact, clearance and tilt
across a drive and its expiry. Movement is limited to 0.14 m/s and
0.20 rad/s under load, with a slower initial rise. Input during closing,
lifting or landing needs a fresh press after the action. Stop, emergency
stop and deliberate gripper takeover still interrupt. This uses simulator
object poses and contacts. Driving here uses manual steering. The saved routine has its own
reviewed crossing. Neither path supports physical robot operation.

In run `20261213-171023-8ffc` the installed wheel at `ae94d6f0f9` ran with
Spatial Desktop `725c9e7`. A Node client used Desktop's existing WebRTC
gateway, the app's keyboard listeners and its stick method. **X** lifted
the right tin 55 mm. **S**, rightward stick input and **W** moved the
robot with the same grasp. Each release returned commanded velocity to
zero. **X** placed the tin 21 cm from its starting point, within 2 mm of
the new table marker, with 1.9 N support and no measured grip. The
previous attempt in `3dc0` stopped before reaching the tin because the
contact stream exceeded the allowed observation gap. No cause was
isolated for that gap. Neither session exercised the physical headset.

In `20261213-171543-058f` the same Desktop input path ran against
the installed wheel at `240fc4272d`. **X** lifted the right tin 56 mm.
**S** for 4.6 s, **A** for 15.6 s and **W** for 5.2 s brought the same
grasp to the kitchen counter. These timings describe one trial. Check
the actual marker when driving. **X** placed the tin at (−1.108, 2.415)
in apartment metres, 2.26 m from the start and 13 mm from the marker.
The hand withdrew and the action returned to ready with 1.9 N support,
zero grip and zero drive. A previous startup (`ab17`) crashed in OpenUSD
while checking the robot asset. The unchanged build started on retry.

### Clearing the left fingers at the counter

In early left-hand controller trials, two runs finished and one stopped
on finger contact. In Desktop run `20261213-210040-bbbd` the operator
carried Tin 2 to (−1.28, 2.44) m. Release was verified, then a finger
caught the upper rim. In 100 samples after the stop the can stayed
upright 2.4 mm from the marker. One finger still touched it at about
0.12 N. The earlier force peak was not captured. Recovery still checked
the original table stance.

**If interrupted**, let the tin settle. When **Release and reset** is
available, press **X**. This leaves the can on its support and withdraws
the hand. The placement stays cancelled. If the tin is already detached,
stable separation can free the interaction without motion. A loaded or
tilted can or a blocked path can prevent recovery.

- `a97bd1407d` checks the landing area during recovery. The open left
  hand can centre once and lift vertically before drawing back.
- `f32c42fde7` slows the descent when the tin reaches the marker early.
- `e928f5b02d` checks grip depth in the finger plane on both sides
  before lifting from the table. The left arm can correct once while
  open and must pass a new measurement before closing.
- `d8d6b0f550` updates grip evidence after recovery verifies separation.
- `54f45864fa` increases pullback when the descending arm drifts both
  forward and right. Unconditional pullback caused lateral misses.
  Commands stay vertical for the last 8 mm. The target, 25 mm tolerance
  and 12 N support stop stay fixed.

| Controller build | Finished | Mean error | Maximum error | Peak sampled support |
| --- | ---: | ---: | ---: | ---: |
| Original motion | 2/14 | n/a | n/a | 13.6 N at stop |
| `f32c42fde7` | 14/14 | 12.0 mm | 19.3 mm | 5.86 N |
| `54f45864fa` | 14/14 | 11.3 mm | 19.1 mm | 5.86 N |

Ten earlier stops involved renewed contact, one exceeded 12 N and one
missed the marker. These are matched MuJoCo development cases in one
kitchen. The final controller replay of the operator's marker finished
within 10.1 mm.

Replaying the post-stop observations offered recovery after stable
support. A Node test of the Desktop controls with a mocked RPC sent
one request on **X**. In MuJoCo, recovery cleared a light pad contact
and refused a can leaning 7.1° on a finger. With a rejected pullback
used to reproduce a miss, recovery waited for support, then verified
zero grip and 1.86 N support.

Shortening the left reach by 4 and 8 mm reproduced a slip after lift.
The can axis crossed the finger plane at 175 and 182 mm from the wrist.
The corrected grasps measured 166 and 167 mm. Both trips and a 12 mm
perturbation finished. A 16 mm miss stopped with open fingers.

<details>
<summary>Controller replay inputs</summary>

For the matched controller cases the local harness used 50 Hz control,
ten 2 ms MuJoCo substeps per tick, simulator contacts and the kitchen
tin start. It requested Tin 2 at 2 s, backed up at 0.06 m/s for 0.70 s
and 0.14 m/s for 4 s, turned left at 0.20 rad/s, drove forward at
0.14 m/s, stopped for 3 s and confirmed the current patch. The
(turn, forward) durations in seconds were (15.70, 5.70), (15.70, 5.40),
(15.70, 5.90), (15.70, 5.60), (15.50, 5.40), (15.45, 5.55),
(15.60, 5.60), (15.15, 5.60), (15.25, 5.50), (15.05, 5.65),
(15.35, 5.50), (15.30, 5.80), (15.05, 5.51), (15.10, 5.52).
The 15.50 s turn included a 0.40 s right sidestep at 0.12 m/s
before advancing. Desktop timings are separate. The deterministic
regressions are in [test_tin_grasp.py](/dimos/robot/unitree/g1/test_tin_grasp.py).

</details>

### Desktop verification

The installed tests exercised the keyboard handlers and real gateway
from Node. They did not cover browser rendering, a headset or hardware.
**X** picked Tin 2, **S** backed out, **A** turned, **W** approached
the counter and **X** confirmed **Place here**.

- On `f32c42fde7`, `6b3d` finished 22.6 mm from the marker and
  returned to ready with no measured hand contact during withdrawal.
  Earlier runs lost grip in transit (`6468`, `7890`), lost fresh
  readings during closing (`4b47`) or missed the entry band (`65de`).
  The slips lacked exact wrist measurements at closing.
- On `e928f5b02d`, `52d6` arrived about 28 mm deep and stopped while
  pinching. **X** on **Release and reset** returned to ready with
  **Line up** available. The grip readout still showed 15.9 N, which
  prompted the recovery evidence fix.
- On `54f45864fa`, `e0be` faulted in hold during concurrent offline
  starts. Joint and IMU readings exceeded 100 ms. Inference took 1.4 ms.
  The cause of the data gap is unconfirmed.
- After the batch, run `20261213-215203-04a8` on the same wheel reached
  the marker from `52d6` at (−1.32, 2.40) m. Final error
  was 10.9 mm. No hand contact was measured in 783 samples from the
  observed withdrawal through rest. **Line up** was available again.
  The descent differed between runs, so this alone cannot isolate the
  effect of the correction.
- On `20261213-215346-3503`, the pickup corrected from about
  187 to 167 mm in the finger plane before closing. The tin lifted
  61 mm. This run used a longer turn and a deeper target at
  (−1.46, 2.50) m. The final error was 14.8 mm.

## Pick again at the counter

Follow the [driving instructions](#driving-after-a-single-pickup) with
Tin 1. After **Place here** finishes, focus Tin 1 in the scene or in
**Control → Routines → Objects**. If the prompt says **Line up**, press
**X** once and wait for stance verification. Confirm the same object and
press **X** on **Pick up**. **Place back** returns it to this pickup spot.
The agent uses `list_actions` and `run_action` with that observation's
verb, target and revision. Refresh before every action. A changed hand,
grasp, or material target movement invalidates the previous selection.

The scene supplies cylinder poses and contacts. The shared
[cylinder proposal](/dimos/manipulation/grasping/cylinder.py) uses the
axis, dimensions, support height and aperture. G1 chooses a feasible
stance and wrist, checks the open hand against neighbours and coordinates
the feet, torso and fingers through the existing GlobalMocap task. The ID
identifies the can. Hand and stance can change after a walk. Slide still
uses the sorting strip.

### What the runs showed

The installed wheel at `1be10fbeeb` ran with Spatial Desktop `15b562a`
in `20261213-191341-eb93`. A Node client used Desktop's keyboard handlers
and WebRTC connection. The scene and G1 were simulated. Configured
start was `tin_approach` and the target remained `tin_1` throughout.

| Input | Observation |
| --- | --- |
| Arm, X on Pick up | 55 mm clear, opposing grip 14.2 N, support 0 N |
| S, A, W with release after each key | 111 sampled hold readings, minimum opposing grip 14.16 N and maximum support 0 N |
| X on Place here | From (−1.390, 0.170) to (−1.155, 2.375) m. Settled 16 mm from the confirmed patch. |
| X on Line up, then X on Pick up | New receipt, 90 mm clear of the counter, opposing grip 18.9 N, support 0 N |
| Agent Place back | Released with 1.9 N support. Hands returned to rest. |
| Agent Pick up, then Place back | 93 mm lift, 19.3 N grip. Ended with 0 N grip and 1.9 N support. |

In a repeat on `c0c421314e` (`20261213-192208-f15b`) the initial
pickup cleared 56 mm and the loaded walk reached the counter. During
**Place here** the tin tilted 8.035°. The controller stopped descent
76 mm above the surface with 20 N grip and 0 N support. The operator
had no supported release option in this pose. We reset simulation.
The pickup receipt stayed successful and the placement was cancelled.

An earlier installed run (`4cde`) interrupted closing on the counter
when the support force exceeded 12 N. A separate failed replay showed
a late step during descent. Moving the ankle targets for an upright right-hand
counter reach 26 mm forward and centring the open hand before
closing gave 95 mm and 94 mm second lifts at two different start times
in isolated MuJoCo. This does not establish which disturbance triggered
`4cde`. The 12 N stop remains active.

### A lost hold

Open **Results**. A completed pickup retains its own receipt. Possession
records which action was active, observation times, hand, method, grip
and support in newtons, clearance, tilt and commanded and measured finger
travel. A failure freezes the first failing reading and stops dependent
steps. A detached can needs 450 ms of continuous separation and support
before another action can start. A supported pinch can require an explicit
**Release and reset**. Nothing retries or substitutes the second can.

In `e3b2`, the installed build captured a first failure during walking
at 2.82 N grip, 0 N support and 3.47° tilt. The original lift had
succeeded. Earlier observations in `8503` lacked that breakdown.

### Limits and reproduction

In isolated MuJoCo starts, swapping the positions of Tin 1 and Tin 2
switched the selected hands. A repeat with
both centred on their sides at the two XY positions observed in `8503`
used a lengthwise axis and zero initial speed. In two separate starts
the right hand lifted Tin 1 and Tin 2 by 88 mm each and set each back
down. These are reconstructed poses. The original drops were not
recorded in full. A different horizontal placement rolled past the
25 mm acceptance radius and the action reported failure.

At the second position, an inward roll at 2 mm/s caused contact outside
the fingers at three different angles. A stationary control at each angle
lifted. Revision `c0c421314e` checks the direction before offering Pick
and checks drift again before descent. The inward case now returns a
reason without a reach. In a separate case a slow outward roll at an
initial 3 mm/s produced a 75 mm lift and a verified setdown. These are
development cases. A held-out success rate is still missing.

The current G1 method is calibrated for the kitchen's 67 × 112 mm
cylinders and two reviewed support patches. It covers upright tins and
a limited range of lengthwise horizontal poses. Only the right hand has
a tested horizontal approach on the high counter. Floor, sink and
crosswise pickups remain unavailable. A verified separation outside
the pickup area can free the hand for another object. World poses and
contacts come from MuJoCo. Unknown real objects, general navigation,
autonomous Clear table, headset input and hardware transfer remain open.

Run the regressions from the DimOS checkout with its test environment
active. The fourth command needs the xArm7 MuJoCo assets. It exercises
the shared proposal, xArm IK and measured contacts and lift in a small
fixture. It does not exercise the full xArm driver or Desktop.

```bash
pytest -q dimos/control/holosoma dimos/robot/unitree/g1/test_holosoma_coordinator.py \
  dimos/robot/unitree/g1/test_tin_actions.py dimos/robot/unitree/g1/test_tin_grasp.py \
  dimos/robot/unitree/g1/test_tote_actions.py dimos/orchestration/test_action_routine.py \
  dimos/robot/unitree/g1/test_whole_body_blueprint.py \
  dimos/robot/unitree/g1/test_{tote_program,tote_walk,tote_execution,tote_artifact}.py
pytest -q dimos/manipulation/grasping/test_cylinder.py
pytest -q -m self_hosted dimos/control/holosoma/test_kinematics.py
pytest -q -m 'mujoco and self_hosted' dimos/robot/manipulators/xarm/test_sim_cylinder.py
```

## Earlier walking trials

### Footsteps during operator drive

DimOS `06e2514a44` keeps the ankle plan while the tin program adjusts the
wrist. After a steering change, velocity integration continues immediately.
Once the new direction holds for 200 ms (240 ms under load) the planner
can resume from the measured stance when both ankle heights are within
5 mm of the nominal floor stance. This is a geometric test. It does not
measure contact. Release and expiry clear the ankle plan immediately.
The five-point mode is Holosoma's. DimOS generates the stepping targets.

We compared `b3b95dbadb` and `1d6aceb121` against `240fc4272d` with
the same simulated G1, kitchen, initial joints and GlobalMocap checkpoint. Use the apartment
plant and live coordinator at 50 Hz with a 2 ms MuJoCo timestep. Spawn at
(−1.30, 0.72, 0.79) m facing −90°. The unloaded sequence starts at 2 s.
Send back for 3.2 s, neutral for 0.12 s, left and right sidesteps for 2.25
and 2.2 s, positive and negative turns for 3 s each and forward for 2.8 s.
The loaded cases start Pick at 2 s. After the lift send back for 4.6 s,
positive turn for 15.6 s and forward for 5.16 s with 0.12 s neutral between
directions. Drive at 0.20 m/s or 0.25 rad/s before the carry limits.
After 2 s at rest request the offered placement.

| MuJoCo replay, one start each | Steps before → after | Combined slip before → after | Torso jerk before → after |
| --- | ---: | ---: | ---: |
| Unloaded steering | 11 → 20 | 0.82 → 0.36 m | 79 → 74 m/s³ |
| Right tin to counter | 3 → 6 | 0.88 → 1.04 m | 87 → 70 m/s³ |
| Left tin to counter | 1 → 11 | 1.24 → 0.94 m | 99 → 71 m/s³ |

These measurements span driving through 0.38 s after release. Count
completed swings with at least 80 ms below 10 N and 15 mm clearance.
Sum contact slip across both feet. Jerk is the RMS magnitude of raw
50 Hz torso third differences. In all three updated drive
intervals, at least one foot carried 10 N at every physics step. Both new counter placements
ended at 1.9 N support and zero grip. The prior left trial stopped on
unexpected finger contact during withdrawal.

The in-place turn still needs work. On the left carry, peak fore-aft
ankle separation during turning fell from 41 to 18 cm. On the right
carry it went from 28 to 12 cm, but slip during that turn increased from
0.40 to 0.60 m. Neither loaded turn produced a qualifying swing. These
are single development comparisons, with no claim of repeatability.

The simulated tin program now releases the pickup lean as the tin rises.
The right grasp comes upright. The left retains 3 degrees of pitch with
a 15 mm setback. The virtual gripper closes a further 0.009 in normalized
opening over the first 10 cm of requested lift. These are simulation
calibrations for this object. Validation retained the grip, tilt, input
expiry and support checks.

The controller kept placement locked on a left sidestep because the
measured clearance settled above 210 mm. While stationary over the
sorting table the wrist can now trim excess height at up to 40 mm/s.
Isolated 1.86 s sidesteps with the corresponding hand reached a supported
table placement on each side.

The first live Desktop runs used the installed WebRTC client and keyboard
handlers in Node. On S, A and W the tracker reported five points, including
both ankles. Every release zeroed drive. On `6013` the right hand ran out
of descent travel on the counter. After coming upright on `597a`, the grip
interrupted after W was released and the tin tipped on the counter.
This did not happen in either of two isolated replays with that build.
Neither test used the visible browser or physical controllers.

With 850 ms between S, A and W, run `bc3e` on `06e2514a44` reached the
counter holding the right tin at 20 N. The place request stopped during
descent when tilt exceeded 8°. A similar MuJoCo replay (4.64 s back,
15.62 s turn, 5.16 s forward, 900 ms pauses, 1.55 s before placement)
reproduced the stop with normal, reduced and zero descent tilt correction.
Increasing the planned pivot lift alone to 92 or 125 mm also failed to
produce a clear swing in the right-hand replay. The controller retained
the tilt limit throughout these tests.

Removing the commanded lateral shift during pivots reduced right turn
slip from 60 to 52 cm. It increased right route RMS torso jerk from
70 to 83 m/s³ and the left placement stopped on unexpected finger contact.
With full swing height and no lateral shift the right route finished in
both timing cases, but the left placement still stopped. Neither variant
produced a qualifying swing on the turn. Both experiments were discarded.

In installed run `20261213-175545-c477` at `06e2514a44`, the same Desktop
input path sent X to pick the right tin, E for 1.86 s and X to place.
The active reference included both ankles, the velocity returned to zero
on release and **Place here** targeted (−1.60, 0.14) m. The tin moved
21 cm and settled at (−1.599, 0.140) m with 1.9 N support and no grip.
After withdrawal, during alignment, a sample fell outside the accepted
capture clock window (5 ms ahead to 100 ms old). The routine reported an
interruption. The log does not distinguish early from late. The clock
check remains in force. This test demonstrated a physical set-down in
simulation, with an unsuccessful action receipt.

#### Previous stationary behaviour

In session `a74d` a drive input switched from the grasp to Walk. The
right tin ended up on its side on the floor. Its tilt made even the
unaffected left tin unavailable. Floor support now requires fresh measured
separation from the robot and a 450 ms dwell. A tin near the feet still
blocks the approach. A detached tin away from the work area is excluded
from the next group. Check the stance and use **Line up at tins** if
needed. This never initiates a move or a retry on its own.

In `20261213-163559-6d29` the installed DimOS wheel at `8b3f9f7717` ran
with Spatial Desktop `725c9e7`. A Node test exercised the app's actual
keyboard listeners and WebRTC client connected to Desktop. X lifted the
right tin 56 mm. W produced one placement notice, zero commanded velocity
and no change in grasp identity. After key release the same target was
selected and X placed it 85 mm outward. S then commanded −0.2 m/s until
release. X realigned the stance and the left pickup became available.
This exercised neither a visible browser nor a headset. Separately, replay
of 61 captured contact frames from `a74d` released the lock on the table
without making the fallen object eligible for pickup.

### Saved definition for Spread tins

The saved definition below has ID
`48942cd15d1a2a9a67e448f17c645713fa2b6dc1c5dd829c553358ea0795933d`.

```json
{
  "version": 2,
  "name": "Spread tins",
  "steps": [
    {"verb": "pick", "target": "item"},
    {"verb": "place", "target": "outward"}
  ],
  "for_each": "tins_in_strip"
}
```

The agent reads `list_actions`, then calls `run_routine` with the saved
ID, current revision and ordered targets from `resolved`. Membership can
change without a new revision. Both clients must supply the complete
reviewed list. The orchestrator freezes it at admission, checks the next
step at dispatch and waits for a matching terminal observation. The menu
retains up to 16 receipts for the current run. A new run replaces it.
Existing version 1 sequences keep their IDs and explicit target binding.

### Measurements for Spread tins

The numbers below describe individual simulator runs. A controller receipt
measures clearance at grasp confirmation. The lateral displacements
compare sampled object positions before lift and after release.

| Session suffix | Input | Result |
| --- | --- | --- |
| `e6b1` | Safari, first saved loop | Desktop requested cancellation during the first reach. The trigger was unresolved. A later feedback fault occurred separately. |
| `5d2b` | Agent skill | Both tins transferred. Outward travel measured 84 and 92 mm. |
| `e89b` | Safari | Two steps succeeded. The left approach stopped at 29 mm depth. After release and reset only the left tin remained. Its retry stopped 34 mm off centre. |
| `84da` | Agent skill | After the open-hand correction was added, the second grip stopped at 199 mm reach. The upper limit remained 198 mm. |
| `4eed` | Agent skill | Both tins transferred. Outward travel measured 85 and 83 mm. |
| `c60b` | Safari, Review → Run once | All four steps confirmed. Outward travel measured 85 and 91 mm. |

Run `20261213-153048-c60b` used the installed DimOS wheel at
`d54822397e` with the live Desktop checkout. The tin program digest was
`4f4dae9dca28903bfa2bcda91b8b673bf435a0fafc2173b67f73a8d25bc45471`.
The operator zip selects the tote candidate and the wheel supplies the tin
skill. Right and left grasp receipts showed 56 and 65 mm clearance and
15.5 and 16.7 N grip respectively. Both placement receipts showed 0.0 N
grip and 1.9 N support. The operator inspected all four results and
disarmed. Subsequent UI changes added **Add** in Objects, reduced panel
height and separated close placement markers. The failed attempts above
preclude a reliability claim. This check covers neither physical sensing
nor general navigation between a table and a counter.

## Earlier operator trials

The sections below retain their original control names. **Objects**
replaces Actions and **Review** replaces Targets. The current room keeps
ordinary prompts next to their objects. The lower strip appears for
placement, execution or recovery.

## Choose a target in the room

**December 13 follow-up.** DimOS `40c5728725` and Spatial Desktop
`ed6f5ea` add point selection and a bounded surface preview to this path.
For the video-derived table, pass the reviewed `--kitchenliving.table-fixture`
as described in the [survey guide](/dimos/experimental/scene_cooking/VIDEO.md).
The unmodified apartment and the measured table are separate scenes.

1. Open Control, choose Room and arm. Walk with W, A, S, D, Q and E.
   Release the keys, face the intended surface and read the action prompt.
   In DimOS `9aff5ea48f` with Spatial Desktop `186b44e` the point of the
   floor marker gives the required heading. The range is horizontal.
   The shaded outline previews the stance or the footprint of a selected
   object. Check the text on the deck for an obstruction or turn direction.
2. Hover an available marker. Click to preview it or cycle with the
   bracket keys. X confirms the selected action. Unavailable actions
   explain which measurement or precondition is missing.
3. For a table move, approach, pick and switch to placement. Use comma
   and period for left and right, add Shift to change depth, or click
   the grid. A second X confirms the visible spot. The controller checks
   the measured object, obstruction and support evidence again.
4. Check for verified release before backing away. In the apartment you
   can also slide either tin from the long side, visit the other tote or
   carry the sand tote to the counter. Use Saved → Targets to preview a
   binding on another object before choosing Run once.

If a command has no reply, inspect the live run before pressing X again.
Spatial Desktop `4eea5d5` scopes X and Run to the current blueprint and
sends the timestamp of the last menu from DimOS `c4127fc247`. A delay
over 1.2 s blocks the first dispatch. The timer uses the skill owner's
clock. Once accepted, a matching live receipt identifies this operator's
action even if the HTTP reply arrives late. Disarm requests cancellation of
a run this client owns. E-stop remains a separate control.

Keep the time between picking and placing short. The [operator wait
study](/docs/benchmarks/robot-loop-20261213/choice-pause.md) shows how a
load can creep even when both pinch readings look good. In the simulation,
after contact loss check for support and use the offered recovery. If
there is no supported recovery, reset the simulation. The stop interrupts
motion and is separate from dropping the object.

## Walk up to the tins

The standard apartment includes two tins at the long edge of the
table. Use the same command below. From the sand tote, back away,
sidestep right along the near edge, walk forward beside the table
until both tins are opposite you and turn left. Stop when the prompt
offers to line up with the tins. The robot must be standing still.
Press X to approach. The end of the approach is the start of the
manipulation routine.

1. Point at the green tin in Room and click to select. C toggles a close
   view. Z changes the preview between sliding and picking that same tin.
   X confirms. After a successful lift, choose the spot 8 cm farther out
   or return to the starting spot. Press X to place.
2. Repeat for the orange tin, then choose Back away. The free hand stays
   open. The opposite tin must stay in place during each move.
3. In Spatial Desktop `b00b3aa`, **Routines → Use last actions** opens an
   editable list of successful choices from this operator. Inspect each
   target, name the routine and use Save. The draft keeps at most 16
   actions from the current provider. Losing observations, driving or
   interrupting a step breaks the sequence. A stationary pause during a
   manual grasp adds no delay to the saved steps.
4. Saved routines are ordinary DimOS action sequences. Start from the
   matching view and check the first action is available. The runtime
   resolves each step again after its predecessor succeeds. Selecting
   **Run** starts execution. Do not retry a rejected step until the
   reason is understood.

In trial 5646 (DimOS `7263c5b0b8`, Spatial Desktop `edfe598`), both
tins were lifted and set down in one browser session. The left tin
moved 91.6 mm along the table and the right moved 86.3 mm in the
opposite direction. Final vertical support was 1.86 N each. The 143.9 s
marked episode held 1,433 frames per camera, 6,780 object observations
and 7,150 policy commands. Two of those topics had no live rate on
Desktop. Inspect the database to check completeness.

This trial used the green tin first. A separate control-loop replay
starting with orange tilted past the 8° limit during a 5 s hold. The
wrist remained nearly fixed as the cylinder rotated in the pinch.
The simulator uses a rigid can, known poses and measured contacts.
These observations do not establish grasp tolerance on a physical can.

## Run

```sh
dimos --transport zenoh --viewer none --dtop run unitree-g1-sonic-wbc \
  --choice backend=mujoco --choice policy=holosoma_global_mocap \
  --choice scene=kitchen_living --choice recording=off --choice localization=truth \
  --kitchenliving.main-spawn=tote_approach \
  '--kitchenliving.tote-scale=[0.75,0.6666666666666666,0.75]'
```

For a staged data directory include the Mid-360 pattern at
`go2_sim/mid360_pattern.npz` alongside the robot and room assets.
Without it the lidar scan task fails even if the cameras work.

Open Spatial Desktop. The task view follows the robot. Map returns to the
existing layers. Use Control to arm the simulator. The deck shows a current
choice, availability, measured forces, progress and cancellation. Use
`[` and `]` to change choice and `X` to execute. The Routines panel lets
you click actions, build an ordered sequence and save it locally. Each
step is rechecked against current evidence. Keep Control open while armed.
Recording was explicitly off in this test. No headset was connected.

The native controller still owns the hands and body. A lift waits with
the grasp held between actions. A stopped routine is not a request to
open the hands. Release and reset requires a supported load. A dropped or
unreachable load may need a fresh simulation.

## Trace from one browser session

The operator drove backwards 31 cm with S, released it and started the
following three previously saved routines with the mouse. No reset or
direct actuator calls between them. Names are local to the account.
Coordinates below are in metres in the apartment frame.

| Routine | Steps | Final measured XY | Target error |
| --- | --- | ---: | ---: |
| Sort left | Approach, pick, place left, return to stance | (−0.4744, −0.0496) | 16 mm |
| Return to centre | Approach, pick, place centre, return to stance | (−0.4659, 0.0737) | 8 mm |
| Deliver and step back | Approach, pick, carry, place on counter, step back | (−0.919, 2.571) | 14 mm |

All three ended with 8.3 N support, no measured finger contact and verified
stance in run `20261213-033707-10cb`. Each release required a continuous
one-second interval of stable hands-free support at the observation rate.
A 500 Hz audit is still needed to exclude shorter contact interruptions.
The last motion took about one minute including withdrawal. A separate
session had a 71 mm miss at the 25 mm hover gate and **failed** before
opening. A weak one-handed grasp in an earlier build prevented lift and
was released only on measured table support.

Candidate SHA-256 `54221a36fa9a5fdb925e2f257850a27700f84b489150e0bcf9b51be18389e116`.
The operator prototype adds stance alignment and a 70 ms temporal smoothing
kernel on the body reference. The earlier evaluation baseline remains frozen.
An experiment aligning the endpoint to the nominal wrists failed the
bounded descent check in both routes on development seed 83. Reducing the
predicted descent drift left 26 and 70 mm errors. Those changes are excluded.

The first version recognized the small sand tote, two table marks and
the counter from a bounded aisle. The run used previously prepared
assets and a local build of the locked voxel mapper via its executable
setting. A clean deployment has separate packaging requirements.

## Two work areas in one room

Use a clean checkout of the matching DimOS revision and its installed
dependencies. From the repository root, seal the program that aligns
above the table before descending. Use an existing local directory for
artifacts or a fresh temporary one as shown here.

```sh
WORK=$(mktemp -d)
python -m dimos.robot.unitree.g1.tote_artifact \
  dimos/robot/unitree/g1/assets/small_tote.json "$WORK/operator.zip" \
  --source-revision "$(git rev-parse HEAD)" --lockfile uv.lock
dimos --transport zenoh --viewer none --dtop run unitree-g1-sonic-wbc \
  --choice backend=mujoco --choice policy=holosoma_global_mocap \
  --choice scene=kitchen_living --choice recording=off --choice localization=truth \
  --kitchenliving.main-spawn=tin_approach \
  '--kitchenliving.tote-scale=[0.75,0.6666666666666666,0.75]' \
  --main-controlcoordinator.tote-action-bundle="$WORK/operator.zip"
```

- **Room** follows the robot. Arm in **Control**, use WASD and Q/E,
  release the keys and look for the prompt over an accessible object.
  X confirms the selected action. To work on the sand tote first use
  `tote_approach` as the spawn. Use `sage_approach` for the far side.
- After lifting, select a table placement with the brackets. Pick a
  position using a 3D mark, the slider, or comma and period. X commits.
  The table strip covers 15 sampled centres at each reviewed edge.
  Align with the moved tote before picking it up again. The carry route
  starts at the centre mark on the sand side only.
- **Routines → Saved → Targets** previews the same actions at the new
  object. Choose every ambiguous destination. **Run once** keeps the
  saved version intact. A saved routine always retains its original
  object unless the operator or agent binds replacement targets.
- Use Cancel on a running action to interrupt it. Check the contacts
  and available recovery before moving again. A release followed by
  withdrawal at the counter can end in *retreated*. This clears the
  robot without claiming a successful placement. **E-stop** is separate.
  See [recording and calibration evidence](/docs/benchmarks/robot-loop-20261213/recording.md).

Run `20261213-055719-0035` used DimOS `f1fa6277d3` and bundle
`b55639d1a32b5ce5bbf7eabbafff5eb85e196e582249e430276deea1fcd29e92`.
The first browser placement moved the sage tote left with 5.5 mm
final error. Applying the sand routine's steps to explicit sage
targets returned it to 9.7 mm from the centre mark. The operator then
walked around the same table, aligned, picked up the sand tote,
carried it to the counter and withdrew. Final error was 22.8 mm with
8.3 N support. One sample during placement reached 26.4 N. Stable
final support alone cannot establish a smooth landing.

This scope excludes obstructed destinations, arbitrary floor placement,
liquid pouring and physical operation. The office video workflow uses a
[separately reviewed table](/docs/benchmarks/robot-loop-20261213/README.md)
with a single object and no counter route.


## Clear the tins on the long edge

Use the same kitchen with `tote_approach` and the sealed program above.
Back away, strafe to the open side, drive towards the middle of the
long edge and turn to face the tins. The Room view follows the walk.
At the long edge the deck offers **Line up at tins**. Use **X** to
align, select **Slide right** or **Slide left**, then **Back away**.
Both actions move an upright tin sideways with a closed hand. The
cylinders are 67 mm across, 112 mm tall and 190 g each. Initial placement,
free space between the tins and nearby clutter limit what is available.

Build a four-step routine from these choices and name it **Clear the tins**.
Saved routines belong to the local workspace. They can be used from the
existing agent skills through `list_actions` and `run_routine`. Recheck the
revision and targets with a fresh listing. A successful start only accepts
the request. Check the observed outcome of all steps.

| Observed motion | Individual X actions, run 0340 | Saved routine, run ceac |
| --- | ---: | ---: |
| Right outward | 127.2 mm | 112.9 mm |
| Left outward | 87.0 mm | 64.9 mm |
| Final support per tin | 1.86 N | 1.86 N |

The two runs used the browser and the normal simulator, each starting
with both tins at rest. The second used the installed DimOS wheel
`c8a18ceefc` with zip digest
`9bc6e262af9066332293996542646c0744fee8f4e7b60210ebe0e5623fbb9d1a`.
The tin plan comes from the installed code. The zip selects the tote
program. No waypoint was sent directly to the running task.

## Inspect the saved episode

[Review a sequence and recover its evaluation conditions](/docs/benchmarks/robot-loop-20261213/operator-choice.md)
describes the Record panel, the receipt reader and the comparison using
the chosen spot. The lower-level inspection below also works on early
episodes without routine IDs.

Change `--choice recording=off` to `--choice recording=on`. Press R
before driving and again after the last result appears. Stop the
simulation when done. The recorder also writes outside episode boundaries.
Use only trusted recordings in a matching Python environment.

```python
import json
from pathlib import Path

from dimos.imitation.dataprep.core import inspect_episodes
from dimos.imitation.dataprep.schema import EpisodeExtractor
from dimos.memory.store.sqlite import SqliteStore
from dimos.robot.unitree.g1.kitchen_workspace import Measurement
from dimos.robot.unitree.g1.tin_actions import DIAMETER, HEIGHT

with SqliteStore(path=Path("session.db"), read_only=True) as db:
    episodes = inspect_episodes(db, EpisodeExtractor())
    episode = next(e for e in episodes.episodes if e.success)
    start, end = episode.start_ts, episode.end_ts
    previous = None
    for row in db.streams["action_menu"].time_range(start, end):
        menu = json.loads(row.data.data)
        if run := menu["run"]:
            current = menu["context"]["current"] or {}
            key = run["state"], run["step"], current.get("action"), current.get("state")
            if key != previous:
                print(round(row.ts - start, 3), key)
                previous = key

    positions = {"tin_1": [], "tin_2": []}
    times = []
    for row in db.streams["simulator_object_contacts"].time_range(start, end):
        batch = {m.snapshot.entity: m for m in row.data.objects}
        assert set(batch) == {"tote_sand", "tote_sage", "tin_1", "tin_2"}
        assert all(m.snapshot.ts == row.ts for m in batch.values())
        times.append(row.ts)
        for tag, series in positions.items():
            obj = batch[tag]
            reading = Measurement.cylinder(
                obj, row.ts, tag, diameter=DIAMETER, height=HEIGHT
            )
            series.append((obj.snapshot.pose[0], reading.observation.support_force))
    print(len(times), "frames, largest gap in seconds", max(b - a for a, b in zip(times, times[1:])))
    for tag, series in positions.items():
        print(tag, "x displacement in mm", 1000 * (series[-1][0] - series[0][0]))
        print("final support in N", series[-1][1])
```

The 99.31 s marked episode in ceac contains 709 menu samples and
4,663 complete four-object observations. Each camera recorded 989 frames.
The menu shows all four transitions to success and a separate routine
success after withdrawal. All four objects share each observation's
solve timestamp. Menu timestamps are receipt times. The maximum observation
gap was 66 ms. The longest motor command gap was 64.45 ms. A saved
episode can contain missed commands and missed force peaks.

The recording shows zero support at 53 right and 33 left samples during
motion. Separate 500 Hz physics runs found 16–20 ms maximum interruptions
per tin, centre rises under 1 mm and peak tilt under 0.8°. Stable final
placement is a measured effect. Continuous sliding contact remains open.
These two simulator-dependent streams must stay out of any deployable
policy inputs.

## Keyboard movement and saved skills

The [operator drive follow-up](/docs/benchmarks/robot-loop-20261213/operator-drive.md) covers the common
keyboard route to the tins, where steering changes the stepping plan,
the red stop during drive, a failed stance check and a complete
MCP execution of the routine saved from this panel.
