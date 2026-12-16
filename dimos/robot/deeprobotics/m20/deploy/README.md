# M20 deployment

DimOS runs on the M20's three boards: GOS (`10.21.31.104`, where `dimos run m20` starts and the navigation runs),
AOS (`10.21.31.103`: the body IMU, the cameras and the motor bus) and NOS (`10.21.31.106`: the lidars' network and
dimSLAM). Each board runs a `dimos host` that takes the modules the blueprint places on it.

A laptop on the robot hotspot reaches GOS through AOS:

```bash
sudo ip route add 10.21.31.0/24 via 10.21.41.1
```

## Setup

1. Robot setup (clocks, the vendor services DimOS replaces): `m20tool setup`.
2. The dimos Hosts, from the dimos checkout on GOS (re-run after changing the checkout, so the boards run the same
   revision):

   ```bash
   bash dimos/robot/deeprobotics/m20/onboard/install_dimos_host.sh gos aos nos
   ```

## Run

```bash
dimos run m20
```

`--choice M20Mode=sim` runs the same navigation on the simulated M20 instead (no robot needed). The real mode runs
only our Rust stack (no DrDDS, rl_deploy or yesense_node); its modules are in
`dimos/robot/deeprobotics/m20/blueprints/m20.py`.

## Walking

The M20 controller (`m20/controller`) on AOS owns the motor bus in place of rl_deploy and runs its walking policy
(rl_deploy's state machine and ONNX runners) on `cmd_vel`, `motion_cmd` (passive, stand, rl_control, lie_down,
joint_damping) and `gait_cmd`. It refuses the bus while rl_deploy runs (a vendor-mode boot). Its gains stay off
(`allow_gains`) until an operator turns them on, so out of the box it runs the state machine without moving anything.
It also serves the joint state and batteries, with the charge-enable request while docked.

Like rl_deploy, it is a service (`m20-controller.service`, with its body IMU as `m20-imu.service`; `install_dimos_host.sh`
installs and restarts both on AOS in rust mode), not part of a run: stopping `dimos run m20` leaves the robot standing
or lying as it was and charging on the dock, and each run reaches the same controller through `M20ControllerClient`.
Its settings are `controller/rust/service/install.sh`'s arguments (`--allow-gains`, `--policy-dir`, ...), kept for the
next install that gives none; `systemctl stop m20-controller` lies a standing robot down.

Offline: `controller/rust` has the MuJoCo backend and its tests (`cargo test`), and the dry-run shadow beside
rl_deploy (`controller/deploy/shadow`, a dev tool, not in the blueprint).
