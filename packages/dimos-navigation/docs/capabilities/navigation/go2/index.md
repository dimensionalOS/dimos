# Go2 mapping

Build a 3D LiDAR map on a Unitree Go2 without ROS. Save and extend the map across runs, or relocalize against an existing map without changing it.

Start with [Go2 setup](/packages/dimos-unitree/docs/platforms/quadruped/go2/setup.md) or try the [navigation stack without a robot](/packages/dimos-unitree/docs/platforms/quadruped/go2/simulation.md) using a recording or MuJoCo simulation.

## Real time mapping

The default `unitree-go2` blueprint maps in real time. The [navigation stack](/packages/dimos-navigation/docs/capabilities/navigation/deep_dive.md) turns the voxel map into a costmap for the path planner.

`dimos --robot-ip ... run unitree-go2`

Loop closure corrects odometry drift, and simulators have none, so it is off under `--simulation`. `--pgovoxelmapper.pgo.loop-closure true` turns it back on there.

## Saving maps between runs

`dimos --robot-ip ... run unitree-go2-map`

The map blueprint saves the map between runs, relocalizes against it, and updates it as the robot explores more or the environment changes. The map is kept in `map_go2.map.db`.

To relocalize against a prerecorded map without updating it, give the default blueprint a map file:

`dimos --robot-ip ... run unitree-go2 --map-file=<map>` (loads `<map>.map.db`)
