# M20 deployment

DimOS runs on the M20's three boards: GOS (`10.21.31.104`, where `dimos run dimos-m20.m20` starts and the navigation runs),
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
   bash dimos/packages/m20/onboard/install_dimos_host.sh gos aos nos
   ```

## Run

```bash
dimos run dimos-m20.m20
```

`--choice M20Mode=sim` runs the same navigation on the simulated M20 in office 555 instead (no robot needed): the sim twin of each hardware module on sim2's MuJoCo. The real mode runs
only our Rust stack (no DrDDS, rl_deploy or yesense_node); its modules are in
`dimos/packages/m20/blueprints/m20.py`.

## Walking

The M20 controller (`m20/controller`) on AOS owns the motor bus in place of rl_deploy and runs its walking policy
(rl_deploy's state machine and ONNX runners) on `cmd_vel`, `motion_cmd` (passive, stand, rl_control, lie_down,
joint_damping) and `gait_cmd`. It refuses the bus while rl_deploy runs (a vendor-mode boot). Its gains stay off
(`allow_gains`) until an operator turns them on, so out of the box it runs the state machine without moving anything.
It also serves the joint state and batteries, with the charge-enable request while docked.

Offline: `controller/rust` has the MuJoCo backend and its tests (`cargo test`), and the dry-run shadow beside
rl_deploy (`controller/deploy/shadow`, a dev tool, not in the blueprint).
