# dimos-m20sim

The Deep Robotics M20 in sim2, the simulator whose physics, IMU, lidar, camera and encoder
modules are in `dimos-simulation`. Each module of the real M20 (`dimos-robots`) has a sim twin
here that takes and publishes the same streams: the controller (the body and its walking
policy on `cmd_vel`), the two Airy lidars, the Yesense body IMU and the two cameras.

- `python -m dimos.m20_sim2.scenes.modules.aic_loop` builds the AIC loop scene once (a city block
  rebuilt from a recording, cut to what MuJoCo's USD reader loads) into dimos's data folder, and
  `python -m dimos.m20_sim2.scenes.aic_premap` maps it into the premap the robot relocalizes
  against, with the patrol's named locations.
- `dimos run m20-sim2` puts the M20 on its `robot_open` spawn point there with the real
  blueprint's navigation stack, dimSLAM, relocalization against the premap and the patrol
  orchestrator (send `patrol` on `orchestrator_request`); a simulated battery drains as it walks
  and charges only when docked within the charger's radius. `--choice RobotCameras=on` adds the
  cameras, `--choice M20Slam=simslam` takes odometry from the true pose instead of dimSLAM.
  `m20-sim2-walk` is the M20 alone, walked on `cmd_vel`.
- The Airys cast their rays with Embree (the `dimos-sim2-ray-scene` crate, built on first use:
  with nix on macOS, with cargo and Intel's Embree release on Linux), every `keep_every`-th
  azimuth step of the real pattern, the kept steps shifting each sweep. One `M20LidarRenderModule`
  casts both Airys' sweeps on one copy of the scene and publishes each on its own twin's `lidar`;
  any sim2 `Raycaster` can take Embree's place through its `raycaster` setting.
- `python -m dimos.m20_sim2.video.record out.pkl --waypoints x,y ...` records a running sim
  (and walks the M20, sends `--goals` to the planner, or `--request patrol` to the orchestrator);
  `python -m dimos.m20_sim2.video.render out.pkl out.mp4` renders it with sim2's camera renderer;
  `python -m dimos.m20_sim2.video.lidar_bench out.pkl` times each stage of a lidar sweep.
- `dimos-m20sim[sim2]` adds MuJoCo 4 with its USD reader and ONNX Runtime (Python 3.11-3.13).
