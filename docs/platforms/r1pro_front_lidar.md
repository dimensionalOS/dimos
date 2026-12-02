# R1 Pro front LiDAR navigation

Branch: `pim/feat/r1pro-front-lidar-nav`. Run: `r1pro-front-lidar-nav`.

This is the November 28 taped Mid-360 experiment, extracted from
`pim/feat/r1pro-nav-diagnostics-session` onto current main. It uses measured
LiDAR for Point-LIO, body clearing and the existing ray-traced voxel map,
MLS planner and holonomic follower. Head and wrist RGB remain available;
predicted camera depth does not enter the map. No private gateway or diagnostics
launcher is required.

## Mount and launch

The sensor is on the angled front panel labelled Galaxea Dynamics. Static cloud
registration against the factory Mid-360 estimated its pose in `base_link`:

| Translation (m) | Roll, pitch, yaw (degrees) |
|---|---|
| 0.233001, 0.002815, 0.242333 | -1.32209, 38.94182, -1.38691 |

The blueprint defines this once as a `RobotModel.with_fixed_frame` mount;
Point-LIO's base-pose conversion and the robot body filter use that same model.
This is an initial registration, not a surveyed extrinsic calibration. Tape
movement invalidates it. Recalibrate after remounting; changing the IP alone is
not enough to support a different mount.

Install the normal R1/native dependencies as for `r1pro-nav`. The addresses and
alternate Livox ports below describe the tested setup, not universal defaults.
Use the operator's normal Desktop connection to the DimOS gateway.

```bash skip
dimos run r1pro-front-lidar-nav --g.viewer none \
  --mid360.lidar-ip 192.168.1.114 --mid360.host-ip 192.168.1.50 \
  --mid360.multicast-ip 224.1.1.6 \
  --mid360.host-cmd-data-port 57101 --mid360.host-push-msg-port 57201 \
  --mid360.host-point-data-port 57301 --mid360.host-imu-data-port 57401
```

## Handoff status

The earlier hardware run improved floor visibility and reached navigation goals,
but route oscillation and slow progress remained. Extracting this branch does not
resolve those planner/follower issues. The branch has local transform and blueprint
wiring checks; the new composition still needs a hardware rerun. Recording and
Wi-Fi diagnostics are separate platform features, not bundled into this experiment.

Other R1 work: `pim/feat/r1pro-joylo-sim2` contains teleop and simulation;
`pim/feat/r1pro-lingbot-nav` uses the factory LiDAR plus LingBot camera depth.
