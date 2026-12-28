# dimos-m20sim

The Deep Robotics M20 in sim2, the simulator whose physics, IMU, lidar, camera and encoder
modules are in `dimos-simulation`. Each module of the real M20 (`dimos-robots`) has a sim twin
here that takes and publishes the same streams: the controller (its walking policy on
`cmd_vel`), the two Airy lidars, the Yesense body IMU and the two cameras. The M20 blueprint's
`sim2` mode puts them in a scene with the robot's navigation stack.

- `dimos run m20-sim2` walks the M20 in the AIC loop, a city block rebuilt from a recording.
  Build that scene once with `python -m dimos.m20_sim2.scenes.aic_loop`.
- `dimos-m20sim[sim2]` adds MuJoCo 4 with its USD reader and ONNX Runtime (Python 3.11-3.13).
