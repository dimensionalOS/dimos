# Sim2

`SimModule` owns the simulation clock, command schedule and physics thread. Each
`PhysicsBackend` implements one fixed step. Cameras, lidars, encoders and IMUs
sample the resulting state at their own rates. Only the physics owner can mutate
the world.

## Run a scene

Use Python 3.12 for the native MuJoCo USD importer.

```sh skip
uv sync --package dimos-simulation --python 3.12 --extra sim2
source .venv/bin/activate
dimos run sim2-basic
```

The [basic blueprint](/packages/dimos-simulation/python/dimos/sim2/examples/blueprints/basic.py) mounts sensor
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

### Choosing a LiDAR backend

The basic blueprint uses `lidar_backend="auto"`. The Mid-360 prefers Embree
on CPU. Other patterns prefer a Vulkan or Metal GPU with ray queries. If a
Mid-360 and an Airy share a scene, the GPU casts both. When only one native
backend is available, all patterns use it. If neither is available, they
use MuJoCo. To require one backend, pass `"gpu"`, `"embree"` or `"mujoco"` to `SimLidarModule` or
`LidarRenderModule`. A supplied `raycaster` factory always takes precedence.
An explicit backend reports errors if unavailable. The module default is MuJoCo.

For example, to try a GPU sweep with the Airy pattern, use these arguments
in a standalone LiDAR attachment.

```python
from functools import partial

from dimos.sim2.examples.modules.scene import BasicScene
from dimos.sim2.sensors.lidar.airy import AiryReturns, AiryScan
from dimos.sim2.sensors.lidar.config import LidarConfig
from dimos.sim2.sensors.lidar.modules.lidar import SimLidarModule

lidar = SimLidarModule.attach(
    BasicScene.mounts.lidar_mount,
    instance_name="lidar",
    sensor=LidarConfig(
        "lidar", pattern=partial(AiryScan, keep_every=3), response=AiryReturns,
        min_range=0.1, max_range=60.0, publish_truth=False,
    ),
    lidar_backend="gpu",
)
```

The GPU casts and packs a whole rotating Airy sweep when only raw points are
requested. Other patterns such as Mid-360, or scans with world-frame truth,
use the selected raycaster on each motion interval. All paths use the same
scheduled scan boundaries and acquisition timestamps. Multiple
`SimLidarDevice` instances on one `LidarRenderModule` share a scene when
their excluded bodies match.

The native extensions can be installed beside the raycasters. In a checkout
their first use can build them with Cargo on Linux or Nix on macOS. The Linux
Embree build fetches the pinned x86-64 release and checks its digest. Wheels
without native extensions can use MuJoCo.

### Mounted devices

Mounted devices announce their robot and joint layout through the hardware
composition. The physics owner resolves mounts once at startup. A device
reads its rows from the same complete observation through `DeviceState`
and submits per-joint targets through `SimActions`.

## Timing

Every [WorldState](/packages/dimos-core/msgs/world_msgs/WorldState.lcm) carries
two timestamps, even when a change packet has no rows.

* `header.time_ns` advances by one fixed step per solve. It drives acquisition
  rates, rolling scan geometry, policy ticks and `SimActions` deadlines.
* `timestamp` is the Unix time (seconds and nanoseconds) when the physics owner
  captured the state. Public IMU, encoder, camera and TF messages use that
  stamp even if they leave different workers later. A camera checks image age
  before and after rendering. Contacts measured on that step share the stamp.

The host uses a monotonic timer to pace the loop. If the host wakes 160 ms late
between the 40 ms and 42 ms steps, physics resumes at 42 ms. A target valid
until 100 ms still has 58 ms of physics left. At 100 ms the simulator holds
the measured joint position unless a new command has arrived. A slow policy
can still miss its deadline while physics continues.

For a controller that needs simulation time, set `publish_sim_time=True` on
the IMU and encoder. In `sim2-basic` the mounted IMU publishes elapsed timestamps
on `imu_mount/sim_imu` alongside `imu_mount/imu`. The unmounted encoder publishes
`sim_joint_state` alongside `joint_state`. A different mount changes the IMU prefix.

A rolling scan uses the recorded wall time at its start. The public cloud's
point offsets interpolate between acquisition stamps, so the scan and TF
stay aligned when the simulator slows down. A backwards wall jump or an
offset exceeding the uint32 limit drops that scan and increments `gaps`.
The next complete window can publish normally.

## Observations

The new world messages change the LCM fingerprints. Rebuild readers and
writers together. In a checkout, add `--reinstall-package dimos-core` to the
`uv sync` command above to regenerate the Python bindings. Convert older
recordings with their original schema before reading them with this one.
CBOR properties carry optional data such as hardware layouts and contacts.

* `observations` carries a complete `world_msgs.WorldState`. Its `bodies` and
  `joints` are typed arrays keyed by numeric entity ID. ID zero identifies the
  world. Every full packet includes the CBOR `path` of each body and joint.
  A body reports its pose, twist and kinematic acceleration at the frame
  origin in world axes. Linear acceleration is zero at rest and equals
  gravity in free fall. An IMU subtracts gravity once to obtain specific force.
  A joint reports ground-truth position, velocity and actuator effort.
* `header` identifies the producer, its sequence and simulation time in
  nanoseconds. Sampling at a lower rate can skip physics steps. Entity IDs
  stay stable within a source and model revision. Readers resolve paths from
  the published table and use those IDs for commands.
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

The [earlier benchmark](https://github.com/dimensionalOS/dimos/tree/705799af8d312ab17c7d9cebe0046b428bd78d24/dimos/sim2/experiments/december)
replays 5,200 kitchen frames and checks the recovered state after dropped
updates. Both streams sent a median 12,349 bytes per kitchen frame. With
2,048 props and 1% moving, a subscriber to the changes stream received a
median 10,561 bytes instead of 352,234. The publisher still captures the full
state. Use complete observations for the G1 control loop and measure both
streams on the target scene before adding incremental delivery.

## Commands and recovery

Send a `world_msgs.SimActions` packet through the `actions` port or `submit` RPC.
The producer sets its source ID and sequence. Its `header.time_ns` identifies
the observation. The targets apply from `apply_at_ns` until the exclusive
end `apply_at_ns + duration_ns`, all on the simulation clock. A late packet
can use only the remaining time. One `JointCommand` per joint gives the
target position, velocity, gains and feedforward effort. NaN marks unset
fields. A joint keeps its target
until replacement or expiry. Expiry holds only the affected joints. A backend
that implements a CBOR operation executes it once on acceptance. MuJoCo and
DimSim reject actions containing CBOR commands, including any accompanying
joint targets.

| Backend | Supported dynamics and controls |
| --- | --- |
| `dimos.sim2.physics.mujoco.MujocoBackend` | Native USD import, free bodies and articulated robots. Each joint command carries position, velocity, kp, kd and feedforward effort. |
| `dimos.sim2.physics.dimsim.backend.DimSimBackend` | DimSim’s Rapier world, free props and planar bases. Use the discovered mounts, or declare namespaces with `partial(DimSimBackend, robots=("base",))`. Command x, y and yaw using the velocity field. Hold sets the requested velocities to zero. |

Use MuJoCo for a G1. The planar backend runs a pinned Rapier dependency in
Deno as a child of the physics owner. Only an explicit step advances it.
The two engines share the observation, command and time contracts. They model
different dynamics. See the [DimSim tests](/packages/dimos-simulation/python/dimos/sim2/physics/dimsim/test_backend.py)
for the room, wall, gravity and push cases and the same serialized planar drive
and stop command exercised on both engines.

`status()` reports time, real-time factor, late steps, accepted and rejected
commands, expired targets, dropped observations and publication faults.
`inspect()` samples the physics owner. `snapshot()` reads the last publication
without stepping. `place()` changes a free root between steps. Sensor `statistics()` distinguish input loss, acquisition
gaps and processing overruns.

## Validation

The [pause test](/packages/dimos-simulation/python/dimos/sim2/test_timing.py) uses a
virtual host clock, real MuJoCo steps and a local scene. Run it from the checkout
root after the simulation setup above. It needs no display or robot weights.

```sh skip
uv export --frozen --only-group test-tools --no-emit-workspace --no-hashes | uv pip install -r -
python -m pytest -q --no-cov --error-for-skips -m "" packages/dimos-simulation/python/dimos/sim2/test_timing.py
```

For the full Sim2 and hardware file suite in a development checkout, run

```sh skip
pytest -m "" packages/dimos-simulation/python/dimos/sim2 packages/app/python/dimos/sim2 packages/dimos-hardware/python/dimos/hardware/test_hardware_file_client.py
```

These tests include worker processes, native rendering and Deno. Run them on a
host with a graphics backend and the simulation dependencies installed.
