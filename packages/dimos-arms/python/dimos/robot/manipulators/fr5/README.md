# FAIRINO FR5

For an FR5 v6 whose controller runs WebAPP 3.9.5; any other model or version is refused at start-up, because the driver depends on that version of FAIRINO's SDK.

## Network

The controller's default address is `192.168.58.2`. To reach it, give your computer's wired (LAN) interface an address on the same subnet, then check the arm answers:

```bash
# <your LAN interface> is the wired port the arm is plugged into, e.g. enp12s0;
# `ip -br link` lists the interfaces.
sudo ip addr add 192.168.58.10/24 dev <your LAN interface>
ping 192.168.58.2
```

## Run

On the pendant, or in the WebAPP at `http://192.168.58.2`, enable the arm first, and leave it in manual mode. It takes commands in manual mode as in automatic mode, and in manual mode it can be dragged by hand, which is how a joint past its limit is brought back (see Faults).

```bash
# Jog the wrist from the keyboard; plan and run trajectories from the Viser UI.
# Loads KeyboardTeleopModule, FR5TwistCoordinator, FR5Connection and ManipulationModule.
uv run dimos run keyboard-teleop-fr5
```

An arm at another address takes `--fr5connection.ip <IP>` after the blueprint name.

The first run downloads FAIRINO's SDK and the arm's model, so it needs internet access once. A computer that only reaches the arm has to run it once with internet access beforehand; the SDK is then kept in `~/.cache/dimos/fairino/`.

The address set with `ip addr add` is lost when the controller restarts or the cable is unplugged: add it again.

## Gripper

With the mounted gripper configured on the controller, `[` requests 100% open and `]` requests 0% open. A dedicated gripper worker serializes and coalesces rapid key presses, pauses any active `ServoJ` session before calling the controller, resets and activates an inactive or faulted jaw with `ActGripper(index, 0)` followed by `ActGripper(index, 1)`, and sends the latest target with non-blocking `MoveGripper` (`block=1`). After the reply, fresh CNDE jaw feedback must show motion complete within one percentage point of the target, or status 2 (contact) while closing, after which `ServoJ` resumes automatically on the next arm command. The confirmation log includes the measured opening and motion status. A timeout leaves the outcome unconfirmed and discards any queued target. Arm startup requires only joint feedback.

The blueprint defaults to jaw index 1 and parallel jaws (type 0). For a replacement, use its controller jaw number (1–16) and jaw type (0 parallel, 1 rotary), as defined in [FAIRINO Python SDK 3.9.5](https://fairino-doc-en.readthedocs.io/3.9.5/SDKManual/PythonRobotPeripherals.html#control-jaws). For example, for rotary jaws at index 2, run:

```bash
uv run dimos run keyboard-teleop-fr5 --fr5connection.gripper-index 2 --fr5connection.gripper-type 1
```

Set the move speed, force, and controller timeout with `--fr5connection.gripper-speed-pct`, `--fr5connection.gripper-force-pct`, and `--fr5connection.gripper-timeout-ms`. The blueprint defaults are 100%, 20%, and 10000 ms.

The planner checks collisions for the gripper too, and plans to the point between its fingertips. It reads the gripper from a URDF, by default DH's PGI-140-80 (`pgi_140_80/pgi_140_80.urdf` in [dim_description](https://github.com/dimensionalOS/dim_description), downloaded on the first run), with the fingers where the controller measures them, and open until it reports them. For another gripper, or another adapter plate thickness (default 0.007 m), run:

```bash
uv run dimos run keyboard-teleop-fr5 --gripper-urdf /path/to/gripper.urdf --gripper-mount-m 0.01
```

The URDF's root link is the mounting face, z towards the fingers. A link whose name ends in `tcp` is where plans end; without one they end at the wrist. Every joint that moves carries a finger. Shapes are boxes, cylinders or spheres, or meshes given by absolute path. A mimic joint's name must sort after the joint it copies. Keyboard jogs turn about the same point as plans end at: the `tcp` link, or the wrist without one.

Set the mounted tool's weight and centre of mass on the pendant for the controller's collision detection.

## Limits

Every joint is told to turn at 0.3 rad/s (17°/s) at most, whether by a keyboard jog, a Viser joint slider or a planned trajectory.

Commands stop 2° short of the controller's soft limits, because the controller faults when a joint reaches one:

| Joint | Soft limit | Commands stop at |
|-------|------------|------------------|
| j1, j5, j6 | ±175° | ±173° |
| j2, j4 | −265° to 85° | −263° to 83° |
| j3 | ±160° | ±158° |

The soft limits are the ones in `config.py` (`FR5_SOFT_LIMITS_DEG`), not read from the controller: change them there if they are changed on the pendant. A joint dragged past where commands stop takes no command until it is dragged back.

Nothing stops a jog at the edge of the arm's reach or before the arm meets itself: keep jogs short and watch the arm.

## Faults

After a fault, a collision or a stop neither the arm nor the gripper takes commands, but the joints are still reported; the log says why. Deal with the cause (drag the arm back inside its limits in the pendant's drag mode and leave that mode, release the emergency stop), then clear the errors and enable the arm from `uv run dimos shell`, without restarting:

```python
app.FR5Connection.clear_errors()
```

Whatever the arm was doing or was told to do while stopped is dropped: a trajectory or a jog has to be given again. It raises an error, and the arm stays stopped, if the cause is still there.
