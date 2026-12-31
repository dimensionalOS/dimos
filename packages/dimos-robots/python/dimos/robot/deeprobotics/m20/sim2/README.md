# The M20 in sim2

The Deep Robotics M20 in sim2 (in `dimos-robots`), the simulator whose physics, IMU, lidar, camera and encoder
modules are in `dimos-simulation`. Each module of the real M20 has a sim twin
here that takes and publishes the same streams: the controller (the body and its walking
policy on `cmd_vel`), the two Airy lidars, the Yesense body IMU and the two cameras.

- `python -m dimos.robot.deeprobotics.m20.sim2.scenes.modules.aic_loop` builds the AIC loop scene once (a city block
  rebuilt from a recording, cut to what MuJoCo's USD reader loads) into dimos's data folder, and
  `python -m dimos.robot.deeprobotics.m20.sim2.scenes.aic_premap` maps it into the premap the robot relocalizes
  against, with the patrol's named locations.
- `dimos run m20-sim2` puts the M20 on its `robot_open` spawn point there with the real
  blueprint's navigation stack, dimSLAM, relocalization against the premap and the patrol
  orchestrator (send `patrol` on `orchestrator_request`); a simulated battery drains as it walks
  and charges only when docked within the charger's radius. `--choice RobotCameras=on` adds the
  cameras, each its own `dimos-sim2-camera` native module (usdcam, H.264, no Python in its render
  path), `--choice M20Slam=simslam` takes odometry from the true pose instead of dimSLAM.
  `m20-sim2-walk` is the M20 alone, walked on `cmd_vel`.
- The Airys cast their rays on the GPU where this machine has one with ray queries, else with
  Embree (sim2's `dimos-sim2-gpu-ray-scene` and `dimos-sim2-ray-scene` crates, built on first use),
  every `keep_every`-th azimuth step of the real pattern, the kept steps shifting each sweep. One
  `M20LidarRenderModule` casts both Airys' sweeps on one copy of the scene and publishes each on
  its own twin's `lidar`; its `lidar_backend` or `raycaster` setting picks another caster.
- `python -m dimos.robot.deeprobotics.m20.sim2.video.record out.npz --waypoints x,y ...` records a running sim
  (and walks the M20, sends `--goals` to the planner, or `--request patrol` to the orchestrator);
  `python -m dimos.robot.deeprobotics.m20.sim2.video.render out.npz out.mp4` renders it with sim2's camera renderer;
  `python -m dimos.robot.deeprobotics.m20.sim2.video.lidar_bench out.npz` times each stage of a lidar sweep, and
  `python -m dimos.robot.deeprobotics.m20.sim2.video.gpu_lidar_bench out.npz` checks the GPU caster against Embree on it.
- `dimos-robots[sim2]` adds MuJoCo 4 with its USD reader and ONNX Runtime (Python 3.11-3.13).
