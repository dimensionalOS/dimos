# Go2 mapping

Build a 3D LiDAR map on a Unitree Go2 without ROS. Save and extend the map across runs, or relocalize against an existing map without changing it.

Start with [Go2 setup](/packages/dimos-unitree/docs/platforms/quadruped/go2/setup.md) or try the [navigation stack without a robot](/packages/dimos-unitree/docs/platforms/quadruped/go2/simulation.md) using a recording or MuJoCo simulation.

## Real time mapping

The default `unitree-go2` blueprint maps in real time. The [navigation stack](/packages/dimos-navigation/docs/capabilities/navigation/deep_dive.md) turns the voxel map into a costmap for the path planner.

`dimos --robot-ip ... run unitree-go2`

Loop closure corrects odometry drift, and simulators have none, so it is off under `--simulation`. `--pgovoxelmapper.pgo.loop-closure true` turns it back on there.

## Saving maps between runs

`dimos --robot-ip ... run unitree-go2-map`

Explore the area, then press Ctrl-C to stop. Look for `PGO premap: saved` in the log. It gives the path to the saved map (by default, `map_go2.map.db`). An empty run creates no map.

Run `unitree-go2-map` again to extend the map. To reuse it without saving changes, pass the map name to the default blueprint:

`dimos --robot-ip ... run unitree-go2 --map-file=map_go2`

`PGO premap loaded` means the mapper has opened the map, not that it knows where the robot is. Scan an area you mapped before and look for `PGO premap: settled`. If the mapper never settles, `unitree-go2-map` leaves the existing map unchanged.
