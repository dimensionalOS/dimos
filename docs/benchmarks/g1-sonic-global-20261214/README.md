# G1 kitchen benchmark · SONIC and Holosoma Global MoCap

14 December 2026 · Sim2 / MuJoCo · local rel70 · offline

[Walking](/docs/benchmarks/g1-sonic-global-20261214/walking.csv) · [Shared previews](/docs/benchmarks/g1-sonic-global-20261214/cross.csv) · [Kitchen tasks](/docs/benchmarks/g1-sonic-global-20261214/actions.csv) · [Checksums and contact measurements](/docs/benchmarks/g1-sonic-global-20261214/verified.json) · [Operator guide](/docs/usage/holosoma.md)

The tests used the Python sources in `734fb61dea`, built locally from `7df34edb5f43` plus the patch identified in the manifest. The rel70 rehearsal uses the small tote bundle, simulator-truth localization and contact feedback. The archive here contains the scored rows and hashes. The local laboratory scripts, raw traces, videos, model weights and wheel are separate from this report.

**Keep Global with the existing kitchen actions for object work.** It made all three counter deliveries. SONIC was smoother on a brisk, unloaded walk. A switch on the basis of that metric would give up the world-space endpoint accuracy the task depends on. No current SONIC equivalent of the native kitchen program is wired in this install. These tests distinguish the task controller, the rolling movement request and the tracking policy.

## What looked like a double step

In all four starts at −0.20 m/s the right foot of the current Global stack landed three times after separate unloaded intervals of at least 80 ms. The nominal timing came from 500 Hz ground contact. Distances use the soles' collision spheres. The requested pose is the current 50 Hz sample interpolated at the contact time. The observed pose is from an exact 500 Hz rerun, checked against every original pose and force sample.

| Right contact | Requested floor gap | Measured gap | Short of requested travel | Peak force in next 50 ms |
| --- | ---: | ---: | ---: | ---: |
| 1.378 s | −1.8 mm | +0.2 mm | −0.1 cm | 305 N |
| 1.664 s | +10.8 mm | −0.3 mm | 4.2 cm | 232 N |
| 1.880 s | +3.3 mm | −0.1 mm | 6.0 cm | 72 N |

The first touch occurs when the requested sole itself intersects the ground. The second arrives early during the requested swing. The foot unloads again before the third. A smooth-looking knee trace can hide both poor floor clearance in the request and a contact timing error in the response. This confirms the symptom on a repeatable reverse start. This test leaves the cause open. Other episodes may differ.

## Driving through each installed controller

[Walking data](/docs/benchmarks/g1-sonic-global-20261214/walking.csv). Medians of the nominal start and seeds 0–2 with independent 0.003 rad SD initial joint offsets. Each row uses 2.5 s of command from rest. Travel is measured along the requested direction. Tail is signed additional motion during the first second after release. Each pair is **SONIC / Global with the SONIC planner**.

| Command | Target | Travel cm | Clear steps | Slip cm | Pelvis jerk m/s³ | Tail cm |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Reverse 0.20 | 50 cm | 6.5 / 57.7 | 0 / 1 | 4.5 / 24.2 | 7.5 / 46.1 | −2.1 / 9.6 |
| Forward 0.20 | 50 cm | 1.1 / 50.6 | 0 / 3 | 1.8 / 20.1 | 8.0 / 26.6 | −0.9 / 12.6 |
| Reverse 0.40 | 100 cm | 64.8 / 113.8 | 0 / 3 | 27.0 / 19.4 | 22.6 / 57.2 | 1.3 / 11.7 |
| Forward 0.40 | 100 cm | 76.6 / 111.8 | 4 / 3 | 4.4 / 19.1 | 17.2 / 36.8 | 20.8 / 12.1 |

Global normally caps the command at 0.20 m/s. The 0.40 rows use a raised cap **in the isolated evaluator only**. A separate nominal −0.40 input with the ordinary cap produced the −0.20 response. SONIC on Global's Model 15 body also only moved 7.5 cm in slow reverse. Accepted velocities, release to zero and absence of arm contact were checked. No falls in the 37 walking trials.

On the nominal reverse, turn, strafe, turn back and forward sequence, the endpoints were 3.4 cm back and 3.7 cm left on SONIC versus 52.0 cm back and 43.0 cm left on Global. Both rotated. A low jerk score while barely travelling is poor evidence of good locomotion. A steady 0.40 forward command was the clearest native SONIC win in foot quality, with about 21 cm of travel after release.

## Giving both policies the same plan

[Paired data](/docs/benchmarks/g1-sonic-global-20261214/cross.csv). The trials captured rolling previews from both DimOS integrations of the SONIC planner. Instrumenting the eight nominal walking trials reproduced all original positions, issued commands, accepted inputs and gait samples exactly. Each preview was then supplied to both trackers on Model 15. SONIC uses joint positions, velocities and heading-normalized orientation. Global additionally consumes a world anchor and measured root. Command limits follow each existing tracker. This is a diagnostic comparison without a task-level handoff.

| Preview from | Motion requested | SONIC response | Global response |
| --- | ---: | ---: | ---: |
| SONIC path, slow reverse | 43.3 cm | 7.3 cm | 39.7 cm |
| Global path, slow reverse | 63.2 cm | 30.3 cm | 58.6 cm |
| SONIC path, faster reverse | 86.0 cm | 68.0 cm | 84.6 cm |
| Global path, faster reverse | 115.1 cm | 106.7 cm | 114.5 cm |

These are nominal runs. On the last preview, repeating both trackers across all four starts yielded **three clear steps for both**. Median jerk was 26.4 versus 57.3 m/s³, with 21.6 versus 19.6 cm slip. Travel was 106.9 versus 114.5 cm. SONIC can step backward smoothly with a better suited reference. The same advantage was absent at low speed. On SONIC's faster forward preview both travelled about 78 cm, with 3.3 versus 8.2 cm slip. The two integrations generate different preview sequences for the same velocity. The results implicate both reference generation and response to it.

## Pick, carry, steer, place and retreat

[All tasks and controls](/docs/benchmarks/g1-sonic-global-20261214/actions.csv). Kitchen observations in these trials come from simulation. The original controller can adapt using live wrist targets, contact and navigation feedback. Its carry path also scales the linear planner input by three to elicit steps at low speed while retaining the load-limited task path. Giving another policy a recording of the executed poses removes that task feedback.

1. **Native Global actions.** All 11 attempts lifted the object. Ten requested placements and all ten settled after release. The other route deliberately ended holding the tote. This includes three counter deliveries, four distinct short table routes, two table repeats, a short curved route and tote steering. On the counter run the left tin moved 2.28 m horizontally. Both opposing pads stayed above 13 N through navigation. Each run had 25 clear steps. The three release endpoints were less than 1 mm apart. Small deterministic changes to initial joints are the only variation.
2. **Reproduce the observed motion from the beginning.** Seven nominal scenes including mirrored totes and repeated pickup prefixes. SONIC achieved 0/7 sustained lifts. Global achieved 2/7, both with Tin 2, and only the short table route settled successfully. It lost the counter tin 2.67 s into navigation. These are replay scores. The motion comes from Global, and both policies are tracking a realized demonstration with fixed hand commands. Neither receives the online action logic. Additional SONIC probes using root-relative or world-corrected three-point targets and the arm target API also missed the sampled pickups. They used recorded targets and direct policy inputs, with no browser or headset.
3. **Start from an identical physical grasp.** Run each policy in shadow on the recorded approach. Apply the original motor commands until movement starts, then give control to the tracker. Poses, hand commands, prefix actuator commands and all prefix contact forces match exactly. Counter runs use three starts, each paired on the same recorded motion. Both kept the tin through navigation in 3/3. At the hand-open cue the tin was **139.5–142.5 cm from target on SONIC** and **13.3–13.4 cm on Global**. The fixed cue opened SONIC's gripper over empty space in every trial. Global settled on the counter 3/3, ending 13.8–13.9 cm from the original point. Neither reproduced a 5 cm target tolerance. Global replay needed 9–12 clear steps and about 1 m combined foot slip. The native kitchen action had 25 clear steps and about 44 cm slip.
4. **Tote steering and short routes.** On the 10.2 s loaded steering sequence, the replayed tote finished 34.4 cm off on SONIC and 2.7 cm off on Global. SONIC had brief gaps in opposing pad force. Both finished holding the tote. On the four short table routes Global settled within 5 cm in 4/4 versus 1/4 for SONIC. The latter settled cleanly in 3/4 at any distance, with renewed hand contact on the fourth. The prescribed 0.94 s retreat after the short placements produced median reverse travel of 5.1 versus 9.4 cm. These small back-and-return motions move the object about 10 cm out and back. They cannot establish delivery performance on their own.
5. **Handoff sensitivity.** Starting SONIC with empty policy history at the counter handoff lost the grip almost immediately. Global still reached the counter. Preserving PD effort when bounding SONIC joint targets put the tin 140.0 cm from the target at opening. This control did not rescue positioning. The shadow experiment is a benchmark technique. There is no validated hot swap.

## Implication

For a next experiment, retain Global's wrist control, navigation and measured support checks. Start with the shared faster preview as a positive control for gait quality. Seek the same clean foot exchange at the slower required speed, measuring reference gap, touchdown time, next lift, loaded slip and release position together. Score a delivery only if it reaches the intended surface and location. A hand-open cue needs a fresh placement check before it could ever be used in a real task.

## Measurement boundaries

The walk used the existing Twist input and coordinator, with repeated input at a 66 ms cadence and explicit zero release. Task trials use action offers and the step evaluator. Physics ran at 500 Hz and control at 50 Hz with the planner result available the next virtual tick. Clear steps require support, at least 80 ms unloaded, 15 mm elevation and support again. Contact slip integrates both feet. Jerk is the RMS third derivative of pelvis XYZ after the DimOS 6 Hz low-pass filter. These are deterministic stepped trials, with no real-time scheduling or camera load. Object support comes from independent solved contact forces. Pickup requires 0.20 s with opposing pads at least 3 N in each required hand, upward support under 0.5 N and 3 cm lift. The raw continuous and gap-tolerant carry results are separate. A 5 cm placement band is descriptive. All distances are also reported continuously.

The comparisons used an isolated simulator. They did not exercise the browser, headset, live stack or robot and provide no evidence of real-time latency or physical transfer. Some trajectories share a prefix and the apartment, geometry, material parameters and controllers were fixed. The cases provide no estimate of real-world success rates.

## Reading the scored rows

- `walking.csv` includes 32 straight runs, two steering runs, two common-body SONIC checks and one ordinary Global speed-cap check. The nominal start is seed −1. The suffix `global40` identifies the raised ceiling.
- `cross.csv` includes 16 combinations of source, direction, speed and tracker, plus 12 repeats. Both policies see identical recorded pose windows. Before a preview is available both receive the initial pose. SONIC supplies its first preview at tick 2 and the Global path supplies its first at tick 100. This can change initial policy history.
- `actions.csv` includes 11 original runs, 14 full motion replays, 18 matched carry trials, one complete actuator replay, two cold starts, two effort-preserving controls and nine arm or three-point probes. The `start_seed` identifies the source trial. The `method` values `drive` and `navigate` mark matched transfers. Select `policy` equal to `sonic` or `global` for the main pairs. The `sonicpd` rows are controls.
- `carry_strict` checks every 2 ms sample. The secondary `carry` field tolerates gaps shorter than 100 ms and requires grip on over 80% of the final 100 ms. `settled` additionally requires the surface height within 15 mm, under 5 mm of final movement, upright within 15 degrees, support of at least 0.5 N and robot force below 0.5 N for the last 200 ms. `open_error_cm` measures horizontal offset when the hand starts opening. `end_error_cm` measures it after settling or falling. Both use the corresponding original run's resting point.
- The original action uses feedback throughout. In the matched trials the body policy still receives simulated joint and IMU feedback, and Global also receives its root state. The gripper receives the recorded commands. The open cue is a diagnostic input. On a missed approach it can release the tin over empty space.
