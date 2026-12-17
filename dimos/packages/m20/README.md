# DeepRobotics M20

DimOS on the M20's three boards: GOS (`10.21.31.104`, where `dimos run dimos-m20.m20` starts and the navigation runs),
AOS (`10.21.31.103`: the body IMU, the cameras and the motor bus) and NOS (`10.21.31.106`: the lidars' network and
dimSLAM). Each board runs a `dimos host` that takes the modules the blueprint places on it.

```bash
dimos run dimos-m20.m20
```

`--choice M20Mode=sim` runs the same navigation on the simulated M20 in office 555 (no robot needed): the sim twin of
each hardware module on sim2's MuJoCo, named after it (`M20Controller`'s is `M20ControllerSim`, `sim.py` beside its
`module.py`). The modules are in `blueprints/m20.py`. `M20ControllerSim` runs the same walking policy on `cmd_vel`
and the Yesense twin's `imu`; it takes no `motion_cmd` or `gait_cmd` and has no docking or battery. In the sim, dimSLAM runs on the Airy
twins as on the robot; `--choice M20Slam=simslam` puts SimSlam in its place, which reads the body's true pose and saves
dimSLAM's compute.

The M20 controller (`modules/controller`) on AOS owns the motor bus in place of rl_deploy and runs its walking policy on
`cmd_vel`, `motion_cmd` and `gait_cmd`. It refuses the bus while rl_deploy runs, and its gains stay off (`allow_gains`)
until an operator turns them on.

Each file in `utils/` lists its own dependencies in a PEP 723 header (`# /// script`), and the package has an extra of
the same name with the same list, so one util can be used without the rest: `pip install "dimos-m20[usd]"`. An extra
still brings the package's own dependencies; the header is what the util itself needs. `dimos/packages/test_util_extras.py`
fails when a header and its extra differ, or a header misses an import, and imports each util in a fresh venv holding
only its header's dependencies.
