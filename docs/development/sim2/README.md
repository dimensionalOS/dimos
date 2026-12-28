# Sim2

`SimModule` owns the simulation clock, command schedule and physics thread. Each
`PhysicsBackend` implements one fixed step. Cameras, lidars, encoders and IMUs
sample the resulting state at their own rates. Only the physics owner can mutate
the world.

## Run a scene

Use Python 3.12 for the native MuJoCo USD importer.

```sh skip
uv sync --python 3.12 --extra sim --extra control
source .venv/bin/activate
dimos run sim2-basic
```

The [basic blueprint](/dimos/sim2/examples/basic.py) mounts sensor
hardware on a joint-driven pusher.

## Hardware and geometry

A blueprint contributes one unmounted scene and any number of mounted
`HardwareModule` instances. The same hardware file streams transport each
module’s namespaced USD and its hashed dependencies. During module discovery,
`compose_scene` attaches parents first, resolves a mount role to its actual USD
prim, verifies spawn bounds, welds fixed mounts and keeps the root physics scene.
The frame name offered by the parent becomes the child’s namespace. A role like
`head` can point to a deeply nested prim. Use the role in TF and the served
USD for geometry. An explicit `scene=UsdModel(...)` is also useful in tests.

The physics and geometry consumers compare a revision derived from canonical
asset names and contents. Hardware publishes only its own TF edges, stamped at
acquisition. The render and raycast models have no dynamics coordinates.
`CameraRenderModule` batches all cameras due at the same acquisition and sends
the images to each device’s declared ports. It owns one renderer per scene.
Rolling lidar retains a bounded history for firing times and counts gaps.
An encoder measures a named subset of joints. The IMU projects world angular
velocity and gravity-subtracted acceleration into its own axes.

Mounted devices announce their robot and joint layout through the hardware
composition. The physics owner resolves mounts once at startup. A device
reads its rows from the same complete observation through `DeviceState`
and submits named joint targets through `ActionCommand`.

## Timing

The physics owner records two values in each complete `WorldState`.

* `header.time_ns` advances by one fixed step per solve. It drives acquisition
  rates, rolling scan geometry, policy ticks and `ActionCommand` deadlines.
* `world.acquired_at_ns` records when the host captured that state. Public IMU,
  encoder, camera and TF messages use this stamp, even if they leave different
  workers later. A camera checks image age before and after rendering. Old
  recordings without this field retain their original elapsed timestamps.

The host uses a monotonic timer to pace the loop. If the host wakes 160 ms late
between the 40 ms and 42 ms steps, physics resumes at 42 ms. A target valid
until 100 ms still has 58 ms of physics left. At 100 ms the simulator holds
the measured joint position unless a new command has arrived. A slow policy
can still miss its deadline while physics continues.

The G1 blueprint opts into `publish_sim_time=True` on its IMU and encoder.
The policy joins `sim_imu` and `sim_joint_state` at each new 20 ms boundary.
These are the same readings as `imu` and `joint_state` with elapsed timestamps.
The timeout on a live velocity request still uses host monotonic time.

A rolling scan uses the recorded wall time at its start. The public cloud's
point offsets interpolate between acquisition stamps, so the scan and TF
stay aligned when the simulator slows down. A backwards wall jump, missing
stamp in a partially stamped scan or offset exceeding the uint32 limit drops
that scan and increments `gaps`. The next complete window can publish normally.

## Observations

The message definitions live in [dimos/messages](/dimos/messages).
The normal build generates their Python bindings. Publisher and reader need
the same schemas. The compact wire layout changes the old LCM fingerprint.

* `observations` carries a complete `world_msgs.WorldState`. Every packet includes
  its ordered names. `body_rows(sample)` views the flat double array as one
  19-value row per rigid link or sensor frame. Each row has position, quaternion
  XYZW, linear and angular velocity, then linear and angular acceleration, in
  world axes at the frame origin. Physical acceleration includes gravity in
  free fall. Joint truth is a standard named `sensor_msgs.JointState` with
  actuator effort. Each full packet replaces the entire set of CBOR properties.
* `header` carries the simulation clock identity, epoch, source, sequence,
  acquisition time in nanoseconds and frame. A sequence measures physics steps.
  Sampling at a lower rate can skip steps. Host clock changes do not advance or
  rewind this clock.
* `publish_changes=True` additionally enables `changes` for subscribers that
  benefit from sparse updates. Subscribe only to that topic on a constrained
  link. It uses the same schema with an explicit base sequence. The publisher
  compares every numeric row and the bytes of each property after dequeue.
  A change packet replaces only the listed rows and property values, keyed
  by `(entity_id, key)`. Adding, removing or reordering a property or a row
  triggers a complete keyframe. The publisher also sends a keyframe every
  `keyframe_interval` publications.
  Independent sensor readers always consume the complete stream.

```python skip
from dimos.sim2.state import WorldMirror

mirror = WorldMirror(snapshot=sim.snapshot)

def on_changes(packet):
    sample = mirror.apply(packet)
    if sample is not None:
        consume(sample)
```

A missing base invalidates the mirror even if every entity is known. The RPC
returns a complete published frame. A newer snapshot supersedes queued packets.
Without an RPC, the mirror waits for a complete keyframe. A receiver must
process a subscription in order. Never feed an incremental packet directly to
a sensor.

The [integrated benchmark](https://github.com/dimensionalOS/dimos/tree/705799af8d312ab17c7d9cebe0046b428bd78d24/dimos/sim2/experiments/december)
replays 5,200 kitchen frames and checks the recovered state after dropped
updates. Both streams sent a median 12,349 bytes per kitchen frame. With
2,048 props and 1% moving, a subscriber to the changes stream received a
median 10,561 bytes instead of 352,234. The publisher still captures the full
state. Use complete observations for the G1 control loop and measure both
streams on the target scene before adding incremental delivery.

## Commands and recovery

Send one `control_msgs.ActionCommand` through the `actions` port or `submit` RPC.
The source supplies a strictly increasing sequence and the observed clock and
epoch. `based_on_time_ns` identifies the measurement. `apply_at_ns` schedules
the command and `valid_until_ns` is exclusive. Late, still valid commands apply
before the next step. Stale epochs, duplicate sequences, malformed values and
unsupported operations reject the whole command. A joint keeps its target
until replacement or expiry. Expiry holds only the affected joints. Optional
CBOR commands execute once on acceptance.

| Backend | Supported dynamics and controls |
| --- | --- |
| `dimos.sim2.physics.mujoco.MujocoBackend` | Native USD import, free bodies and articulated robots. Named position, velocity, kp, kd and feedforward effort interfaces form one motor command. |
| `dimos.sim2.physics.dimsim.backend.DimSimBackend` | DimSim’s Rapier world, free props and planar bases. Use the discovered mounts, or declare namespaces with `partial(DimSimBackend, robots=("base",))`. Command x, y and yaw through the velocity interface. Hold sets the requested velocities to zero. |

Use MuJoCo for a G1. The planar backend runs a pinned Rapier dependency in
Deno as a child of the physics owner. Only an explicit step advances it.
The two engines share the observation, command and time contracts. They model
different dynamics. See the [DimSim tests](/dimos/sim2/physics/dimsim/test_backend.py)
for the room, wall, gravity and push cases and the same serialized planar drive
and stop command exercised on both engines.

`status()` reports time, real-time factor, late steps, accepted and rejected
commands, expired targets, dropped observations and publication faults.
`inspect()` samples the physics owner. `snapshot()` reads the last publication
without stepping. `place()` changes a free root between steps. A new run gets
a new clock identity. Sensor `statistics()` distinguish input loss, acquisition
gaps and processing overruns.

## Validation

Run the [pause test](/dimos/sim2/test_timing.py) with the simulation dependencies
above. It uses a virtual host clock, real MuJoCo steps and a local scene.
It requires neither a display nor G1 weights.

```sh skip
python -m pytest -q --no-cov --error-for-skips -m "" dimos/sim2/test_timing.py
```

On a graphics host, the [G1 integration test](/dimos/robot/unitree/g1/test_sim2_observations.py)
also checks the transform chain at the raw Mid360 scan timestamp and the
commands issued by GR00T.

```sh skip
python -m pytest -q --no-cov --error-for-skips -m self_hosted dimos/robot/unitree/g1/test_sim2_observations.py
```

For the full Sim2 and hardware file suite, run

```sh skip
pytest -m "" dimos/sim2 dimos/hardware/test_hardware_file_client.py
```

These tests include worker processes, native rendering and Deno. Run them on a
host with a graphics backend and the simulation dependencies installed.
