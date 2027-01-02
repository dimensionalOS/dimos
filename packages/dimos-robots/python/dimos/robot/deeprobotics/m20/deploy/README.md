# M20 deployment

To try Deep Robotics Lynx M20 navigation without a robot, choose one simulation route.

- **Source checkout.** From the repository root, run `uv sync`, then
  `uv run dimos run m20 --choice M20Mode=sim`. This selects MuJoCo in the [`m20` blueprint](../blueprints/m20.py).
- **`dimos` 0.0.16.post1 wheel.** We recommend Python 3.12.
  In a separate environment, install `dimos[sim,cpu]==0.0.16.post1`
  and run `dimos run m20-sim-nav`. The `sim` extra supplies MuJoCo and the MJCF converter.
  The `cpu` extra supplies ONNX Runtime for the walking policy. The wheel already includes the Rerun viewer.

Both routes need Git and network access to fetch the [MJCF model, meshes and walking policy](../model.py)
from `DeepRoboticsLab/sdk_deploy` on the first blueprint import. Building missing
[native navigation modules](../../../../../../../../docs/installation/packages.md#native-modules)
requires Nix with `nix-command` and `flakes` enabled.

> [!WARNING]
> The wheel's `m20` targets real hardware. In a checkout, `m20` defaults to the vendor hardware stack.
> Read [Robot Safety](../../../../../../../../docs/platforms/safety/index.md)
> before starting the board setup below.

Both hardware setups assume you have access to `m20tool`. In this checkout,
`dimos run m20` runs the real M20 on one of two stacks, picked with `--choice M20Mode=...`:

- `vendor` (default): the vendor's motion control and LIO. DimOS runs on GOS alone and reaches them through
  basic_server on AOS and the drdds-zenoh-bridge on NOS.
- `rust`: our Rust stack alone (no DrDDS, rl_deploy or yesense_node), with modules on all three boards.

The boards are GOS (`10.21.31.104`, where `dimos run m20` starts and the navigation runs), AOS (`10.21.31.103`: the
body IMU, the cameras and the motor bus) and NOS (`10.21.31.106`: the lidars' network). A laptop on the robot hotspot
reaches GOS through AOS:

```bash
sudo ip route add 10.21.31.0/24 via 10.21.41.1
```

## Vendor stack

Boot the robot in vendor mode (`m20tool boot_mode vendor --now`), then set it up once from the dimos checkout on GOS,
with its venv active:

```bash
bash packages/dimos-robots/python/dimos/robot/deeprobotics/m20/deploy/setup.sh
```

The script:

- builds the bridge against the drddslib on GOS and installs it on NOS as `drdds-zenoh-bridge.service`
- runs the vendor LIO alone in place of vendor localization (a drop-in on NOS `localization.service`)
- masks the vendor services that compete with DimOS: GOS `rsdriver`, NOS `planner`, `hsLidar` and `multicast-relay`,
  and on vendor release 1.2 NOS `traversability_estimation` and `global_planner`

It runs on vendor releases 1.1.7 and 1.2.0.1. Run it again after a vendor update or rollback: the bridge is built for
the drddslib it finds.

Then run, naming NOS (the bridge) as the robot:

```bash
dimos --robot-ip 10.21.31.106 run m20
```

### Before a vendor update

The vendor installers restart these services and fail on a masked one, so take the setup off first.

On GOS:

```bash
sudo systemctl unmask rsdriver.service
```

On NOS (the last two units exist on release 1.2 only):

```bash
sudo systemctl disable --now drdds-zenoh-bridge.service
sudo rm /etc/systemd/system/localization.service.d/10-dimos-lio.conf
sudo systemctl daemon-reload
sudo systemctl unmask planner.service hsLidar.service multicast-relay.service
sudo systemctl unmask traversability_estimation.service global_planner.service
```

## Rust stack

Each board runs a `dimos host` that takes the modules the blueprint places on it.

1. Robot setup (clocks, the vendor services DimOS replaces): `m20tool setup`.
2. The dimos Hosts, from the dimos checkout on GOS (re-run after changing the checkout, so the boards run the same
   revision):

   ```bash
   bash packages/dimos-robots/python/dimos/robot/deeprobotics/m20/onboard/install_dimos_host.sh gos aos nos
   ```

```bash
dimos run m20 --choice M20Mode=rust
```

### Walking

The M20 controller (`m20/controller`) on AOS owns the motor bus in place of rl_deploy and runs its walking policy
(rl_deploy's state machine and ONNX runners) on `cmd_vel`, `motion_cmd` (passive, stand, rl_control, lie_down,
joint_damping) and `gait_cmd`. It refuses the bus while rl_deploy runs (a vendor-mode boot). Its gains stay off
(`allow_gains`) until an operator turns them on, so out of the box it runs the state machine without moving anything.
It also serves the joint state and batteries, with the charge-enable request while docked.

Offline: the crate `dimos-m20-controller` has the MuJoCo backend and its tests (`cargo test`), and the dry-run
shadow beside rl_deploy (`controller/deploy/shadow`, a dev tool, not in the blueprint).
