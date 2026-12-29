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

The basic blueprint uses `lidar_backend="auto"`. It tries a hardware Vulkan or
Metal adapter with ray queries, then Embree on CPU, then MuJoCo. To require
one backend, pass `"gpu"`, `"embree"` or `"mujoco"` to `SimLidarModule` or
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
and submits named joint targets through `ActionCommand`.

## Timing

Every [WorldState](/packages/dimos-core/msgs/world_msgs/WorldState.lcm) carries
two timestamps, even when a change packet has no rows.

* `header.time_ns` advances by one fixed step per solve. It drives acquisition
  rates, rolling scan geometry, policy ticks and `ActionCommand` deadlines.
* `acquired_at_wall_ns` records Unix time at capture for latency analysis.
  Both values travel with the sample even if the worker publishes it later.

Set `.global_config(use_sim_time=True)` on a blueprint to follow physics.
The `sim2-basic` and `unitree-g1-sim2` examples enable it. The framework
default is off. A module can override the graph with `use_sim_time=False`
for live input or an external service. Keep one physics owner per transport
domain and `clock_topic` (default `clock`). Each exported observation sends
its small `common_msgs.SampleHeader` on this topic. A consumer can miss ticks
and catch up at the next observation. Delivery across topics is asynchronous.

| Operation | Simulation enabled | Host mode |
| --- | --- | --- |
| Python `self.time()` or Rust `clock.time()` | Latest physics stamp | Unix time |
| Python `self.clock.now()` or Rust `clock.instant()` | Elapsed physics time | Monotonic host clock |
| IMU, encoder, camera, contact and TF data | Physics time at acquisition | Unix time at acquisition |
| Lidar scan start and point offsets | Original simulated firing times | Interpolated acquisition times |
| Host pacing, transport timeouts and live operator watchdogs | Host monotonic | Host monotonic |

Stamp a derived measurement from the input that produced it. Use the module
clock for deadlines and newly generated events. An IMU sample taken at 40 ms
keeps that stamp even if its handler runs at 60 ms. In host mode a backwards
wall adjustment can make a scan impossible to interpolate. Either mode drops
a sweep whose point offsets cannot fit in unsigned 32-bit nanoseconds.

With simulation enabled, SQLite and MCAP record observation times from the
message, including the first transform of a TF batch and the `SampleHeader`
of a `WorldState`. Unstamped events take the latest graph time at receipt,
even when the clock topic is filtered out. MCAP `log_time` still records
host receipt for diagnostics. dimOS replay uses `publish_time`. Include
the clock topic when recording if downstream modules need ticks on replay.
Replay restores the original clock topic, including names like `sim/ticks`, from
the recording. Use the same `clock_topic` for consumers. Replay a recorded clock
once per run. Looping would rewind it while consumers still hold the previous
run's state, so replay rejects that combination.

Streaming joint and Twist velocity tasks assume live input by default. Set
`live_input=False` for a simulated producer whose watchdog should pause with physics.

Python modules can use `self.sleep(seconds)`, `await self.clock.sleep_async(seconds)`
or `self.clock.ticks(period)`. A synchronous wait returns true on interruption.
Rust modules declare `#[clock] clock: dimos_module::time::Clock` and use
`clock.sleep(delay).await` or `clock.interval(period)`. Check `self.clock.ready`
or Rust `clock.ready()` before acting on the first stamp. Zero is a valid
acquisition. Timers skip missed periods and a pause freezes graph time.

If the host wakes 160 ms late between the 40 ms and 42 ms steps, physics
resumes at 42 ms. A target valid until 100 ms still has 58 ms of physics
left. If only the policy stalls while physics keeps running, its old target
expires at 100 ms and the simulator holds the measured joint position.
A shared clock cannot guarantee CPU time for the policy.

`set_playback_rate(0.35)` changes host pacing while preserving the fixed
step size. `set_paused(True)` acknowledges between steps. Queued observations
may still arrive. Sensor rate warnings count publications per simulated
second. Compare `real_time_factor` with `playback_rate` in the simulator
status to check host throughput.
Call `set_paused(False)` to continue. To reset, restart the
whole graph. New runs get a fresh clock ID and reject previous commands.
Python clock consumers can register `on_reset` callbacks for epoch changes.
Stateful native modules stop on an epoch change so that old estimates and
control commands cannot cross into a new episode.

## Observations

Adding `acquired_at_wall_ns` changes the LCM fingerprint. Rebuild readers and
writers together. In a checkout, add `--reinstall-package dimos-core` to the
`uv sync` command above to regenerate the Python bindings. Convert older
recordings with their original schema before reading them with this one.
CBOR properties carry optional data such as hardware layouts and contacts.

* `observations` carries a complete `world_msgs.WorldState`. Every packet includes
  its ordered names. `body_rows(sample)` views the flat double array as one
  19-value row per rigid link or sensor frame. Each row has position, quaternion
  XYZW, linear and angular velocity, then linear and angular acceleration, in
  world axes at the frame origin. Physical acceleration includes gravity in
  free fall. Joint truth is a standard named `sensor_msgs.JointState` with
  actuator effort. Each full packet replaces the entire set of CBOR properties.
* `header` carries the simulation clock identity, epoch, source, sequence,
  simulation time in nanoseconds and frame. A sequence measures physics steps.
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

The [earlier benchmark](https://github.com/dimensionalOS/dimos/tree/705799af8d312ab17c7d9cebe0046b428bd78d24/dimos/sim2/experiments/december)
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
until replacement or expiry. Expiry holds only the affected joints. A backend
that implements a CBOR operation executes it once on acceptance. MuJoCo and
DimSim reject actions containing CBOR commands, including any accompanying
joint targets.

| Backend | Supported dynamics and controls |
| --- | --- |
| `dimos.sim2.physics.mujoco.MujocoBackend` | Native USD import, free bodies and articulated robots. Named position, velocity, kp, kd and feedforward effort interfaces form one motor command. |
| `dimos.sim2.physics.dimsim.backend.DimSimBackend` | DimSim’s Rapier world, free props and planar bases. Use the discovered mounts, or declare namespaces with `partial(DimSimBackend, robots=("base",))`. Command x, y and yaw through the velocity interface. Hold sets the requested velocities to zero. |

Use MuJoCo for a G1. The planar backend runs a pinned Rapier dependency in
Deno as a child of the physics owner. Only an explicit step advances it.
The two engines share the observation, command and time contracts. They model
different dynamics. See the [DimSim tests](/packages/dimos-simulation/python/dimos/sim2/physics/dimsim/test_backend.py)
for the room, wall, gravity and push cases and the same serialized planar drive
and stop command exercised on both engines.

`status()` reports time, real-time factor, late steps, accepted and rejected
commands, expired targets, dropped observations and publication faults.
`inspect()` samples the physics owner. `snapshot()` reads the last publication
without stepping. `place()` changes a free root between steps. A new run gets
a new clock identity. Sensor `statistics()` distinguish input loss, acquisition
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
