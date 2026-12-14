# Learned locomotion references with wrist control

The missing HGPT/Local input path can reuse the released SONIC locomotion planner as a **kinematic reference generator**. The planner outputs root XYZ/WXYZ plus 29 G1 joints before the SONIC encoder/decoder; its latent and actuator outputs are not used by another tracker. The shared `dimos.control.sonic.motion_planner` functions now encode requests, validate predictions and resample 30→50 Hz for both the existing SonicPipeline and standalone generation. Existing SONIC mode handling, asynchronous planning, expiry, observations, encoder/decoder and motor output remain in their current owners.

`dimos.robot.unitree.g1.motion_reference.MotionWristRetargeter` imposes desired pelvis-relative wrist poses on each learned reference frame. It solves waist and arms together, retains the learned torso pose as a soft objective, bounds delivered upper-body reference velocity, and preserves root and leg motion exactly. It reports delivered position/orientation residuals and rejects invalid or out-of-range references. It neither claims to observe human feet/torso nor commands motors. It is not the fixed-torso arm-only adapter and introduces no clutch. Collision/load/dynamic feasibility still require physical evaluation.

The planner is NVIDIA GEAR-SONIC revision `6733128a3d8a523b1418b06bca3cdf61c8b0987f`, SHA256 `39b553e197f62f077975ba38512bc04781a3fc37c2af7c6756e04629f760edea`, installed through the existing model mechanism. Upstream planner contract: `NVlabs/GR00T-WholeBodyControl/gear_sonic_deploy/src/g1/g1_deploy_onnx_ref/include/localmotion_kplanner.hpp`. HGPT's released online GMR retargeter consumes full-body Noitom/Xsens motion; it is not a three-point motion generator. Holosoma-Local requires dense references. This composition is an explicit new reference-generation path, not a claim that either tracker natively accepts sparse AVP poses.

## First physics screen

All six cases use the same apartment/Model15/Dex/camera-mass plant, seed 0, 50 Hz reference, unchanged dense-error gates, native tracker gains/history and the bounded PD encoding. Each lasts 240 policy frames (4.8 simulated seconds) and includes idle, walking and stopping. The wrist condition smoothly changes both wrist goals by +5 cm forward and +8 cm up during the walk, then holds them. Its root and leg reference arrays match the base condition bit for bit. No inference/policy switching occurs within a trial.

| Tracker | Condition | Dense gates | Travel | World wrist RMSE | Pelvis-relative wrist RMSE |
| --- | --- | --- | --- | --- | --- |
| HGPT | Base | Fail | 0.368 m | 0.175 m | 0.014 m |
| Local | Base | Pass | 0.489 m | 0.096 m | 0.005 m |
| SONIC | Base | Fail | 0.400 m | 0.154 m | 0.010 m |
| HGPT | Wrist goals | Fail | 0.368 m | 0.166 m | 0.019 m |
| Local | Wrist goals | Pass | 0.479 m | 0.102 m | 0.013 m |
| SONIC | Wrist goals | Pass | 0.413 m | 0.138 m | 0.010 m |

All completed without a fall or velocity fault. The failed cases exceed the fixed 0.15 m world-wrist error threshold; pelvis-relative tracking alone does not establish world/object precision. Terminal root speed is 0.005–0.017 m/s. These are one-seed screens, not reliability or payload qualifications. HGPT here is evaluated on the matched Model15 plant, not its separate 5010 deployment plant.

Twelve planner calls measured 15–30 ms on the local Mac, so planner inference must stay outside the 20 ms actuator cycle. Wrist retargeting measured 0.67 ms p95 per reference frame; that does not bound a full live lookahead-window update. Live scheduling, late-result handling, input expiry/recovery, current operator-pose updates and control-thread budget remain to implement/measure before enabling these modes. No new live mode is advertised in this change.

## Reproduce and inspect

`99f5e66a2cc244f4c68da3aa557dc0a7/g1_learned_reference` contains both pinned references, their construction protocols and `demo_generate.py`/`demo_retarget.py`. It contains no weights. Normal `get_data("g1_learned_reference")` supplies the fixtures. Run:

```bash
dimos evals run dimos.evals.suites.g1_learned_reference \
  --agent dimos.evals.agents.g1_tracker \
  --set policy=holosoma_local --set joint_target_limits=preserve_pd
```

Repeat with `policy=humanoid_gpt` and `policy=sonic`. The suite uses unchanged `grade_dense`; the additional 0.15 m forward-travel screen is reported from the saved trace separately. The compact checked-in JSON records measurements, trace hashes and local artifact locations. Full records, report and the 120-frame review video are under `outputs/shared-motion-reference-20261212/`. The video replays recorded states with the classic MuJoCo renderer; it is not a live camera stream.

The current native-diagnostic override was retained for these Holosoma runs. Normal Linux/Nix native packaging remains an existing unfinished deliverable. Cameras are physically present in the plant but do not render in these isolated evals. Real-time all-camera performance, physical AVP/controller acceptance, turning, loads, tote handling, multi-seed robustness and runtime transfers remain pending. The separate live Holosoma-Global session was not restarted or actuated by these experiments.
