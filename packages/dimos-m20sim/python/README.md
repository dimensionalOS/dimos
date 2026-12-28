# dimos-m20sim

The Deep Robotics M20 in sim2, the simulator whose physics, IMU, lidar, camera and encoder
modules are in `dimos-simulation`. Each module of the real M20 (`dimos-robots`) has a sim twin
here that takes and publishes the same streams: the controller (the body and its walking
policy on `cmd_vel`), the two Airy lidars, the Yesense body IMU and the two cameras.

- `python -m dimos.m20_sim2.scenes.aic_loop` builds the AIC loop scene once (a city block
  rebuilt from a recording, cut to what MuJoCo's USD reader loads) into dimos's data folder.
- `dimos run m20-sim2` puts the M20 on its `robot_open` spawn point there with the real
  blueprint's navigation stack; `m20-sim2-premap` adds relocalization against the AIC premap,
  `m20-sim2-walk` is the M20 alone, walked on `cmd_vel`.
- `python -m dimos.m20_sim2.video.record out.pkl --waypoints x,y ...` records a running sim
  (and walks the M20, or sends `--goals` to the planner); `python -m dimos.m20_sim2.video.render
  out.pkl out.mp4` renders it with sim2's camera renderer.
- `dimos-m20sim[sim2]` adds MuJoCo 4 with its USD reader and ONNX Runtime (Python 3.11-3.13).
