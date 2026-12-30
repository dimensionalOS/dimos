# Transports

Transports connect **module streams** across **process boundaries** and/or **networks**.

* **Module**: a running component (e.g., camera, mapping, nav).
* **Stream**: a unidirectional flow of messages owned by a module (one broadcaster → many receivers).
* **Topic**: the name/identifier used by a transport or pubsub backend.
* **Message**: payload carried on a stream (often `dimos.msgs.*`, but can be bytes / images / pointclouds / etc.).

Each edge in the graph is a **transported stream** (potentially different protocols). Each node is a **module**:

![go2_nav](../assets/go2_nav.svg)

## What the transport layer guarantees (and what it doesn’t)

Modules **don’t** know or care *how* data moves. They just:

* emit messages (broadcast)
* subscribe to messages (receive)

A transport is responsible for the mechanics of delivery (IPC, sockets, Redis, ROS 2, etc.).

**Important:** delivery semantics depend on the backend:

* Some are **best-effort** (e.g., UDP multicast / LCM): loss can happen.
* Some can be **reliable** (e.g., TCP-backed, Redis, some DDS configs) but may add latency/backpressure.

So: treat the API as uniform, but pick a backend whose semantics match the task.

## Choosing a backend

dimOS uses **Zenoh** by default. It carries typed messages between modules without a ROS 2 installation. The LCM binary encoding of a message is independent of the transport. For example, a camera frame can use that encoding over Zenoh.

* To connect to a ROS 2 graph, bind the streams you need to [`ROSTransport`](#using-transports-with-blueprints). This requires `rclpy`.
* For a [Cyclone DDS topic](#dds-transport) with an `IdlStruct` message, use `DDSTransport` on that stream. See [Installing the DDS transport](/packages/dimos-core/docs/usage/transports/dds.md).
* To work with an existing LCM multicast system, select `lcm`. UDP multicast is best-effort.

The global `--transport` option (`DIMOS_TRANSPORT`) selects the default stream and RPC backend, either `zenoh` or `lcm`. It leaves explicit ROS 2 and DDS stream bindings in place.

```bash
dimos --transport=lcm run unitree-go2
dimos --transport=zenoh run unitree-go2
```

For delivery settings, including best-effort camera and point cloud streams, see [per-topic QoS](#per-topic-qos).

## Zenoh

### What the default talks to

A stock zenoh session is pinned to localhost. It listens on `tcp/127.0.0.1:0` and
scouts for peers over loopback only, so sibling dimOS processes on this machine
find each other and nothing on the LAN can link to them.

Peers on this machine carry their data through shared memory, not the socket.
Zenoh negotiates it per link at handshake, a remote peer keeps getting the
payload over TCP.

Reaching off the machine is opt-in

| You want                                    | Pass                          |
|---------------------------------------------|-------------------------------|
| A robot, dialed directly                    | `--robot-ip 192.168.1.42`     |
| Any other peer or a router, dialed directly | `ZENOH_CONNECT=tcp/host:7447` |
| Peers discovered across the LAN             | `ZENOH_SCOUTING=1`            |
| Scouting on one named interface             | `ZENOH_INTERFACE=wlan0`       |

Every one of these unpins the listener back to zenoh's all-interfaces default.

In checkouts that support `--domain-id`, use `--domain-id office2` or `DIMOS_DOMAIN_ID=office2`
to isolate streams and RPCs across transports. The legacy aliases `--zenoh-domain` and
`ZENOH_DOMAIN` are still accepted. Zenoh prefixes keys under
`dimos-domains/office2/`, LCM hashes non-empty domains into 5000 deterministic UDP multicast ports
(`12700..17699`), and [DDS](#dds-transport) maps them to integer domains. If you leave the ID unset, dimOS
deterministically derives a default domain ID from the machine ID and workspace directory (Git
repo/worktree root, or cwd outside Git), and reads a workspace root `.env` from subdirectories as
well. Sibling checkouts/worktrees and separate machines are isolated by default on Zenoh (and
hash-separated across LCM's 5000 ports and DDS's 101 domains), while tools invoked inside the same
checkout (`dimos shell`, `dimos topic`, `dimos status`, `dimos stop`, `dimos restart`, `dimos mcp`)
auto-bind with no flags.

Tools invoked outside a checkout use their own cwd's domain; registry commands (`status`, `stop`,
`restart`, `mcp`) report runs active in other domains so you can target them with
`--domain-id <domain>`. Pass `--domain-id ""` (or `DIMOS_DOMAIN_ID=""`) to opt into the unscoped
default namespace (`dimos/`, LCM port `7667`, DDS domain `0`). Cross-machine workflows
(`--robot-ip`, external fixed-key bridges, or split stacks) require both sides to share an explicit
`DIMOS_DOMAIN_ID`; blueprints that talk to fixed-key onboard bridges or pair across machines out of
the box (`go2-dds`/`go2-nav`/`go2-nav-viewer`, split `teleop-openarm-mini-*`) pin
`domain_id=""` by default and still accept `--domain-id` / `DIMOS_DOMAIN_ID` overrides. A hosted
run (`Blueprint.hosted()`, placed on `dimos host` daemons) pins its run id as its domain. A rerun
bridge subscribes only to its own domain by default and drops the domain from entity paths; set
`all_domains=True` (`--rerunbridgemodule.all-domains true`) to watch every domain on the bus.
`dimos topic` shows the active domain's keys.

**Two ways to override for one run or for your shell:**

1. **CLI:** `dimos --transport=zenoh ...` or `dimos --transport=lcm ...` (see [CLI](/packages/dimos-core/docs/usage/cli.md) for precedence with `.env` and blueprints).
2. **Environment:** `DIMOS_TRANSPORT=zenoh` or `DIMOS_TRANSPORT=lcm`.


Architecture notes (Rerun bridge) live under [Zenoh](#zenoh) in PubSub transports below.

### Per-topic QoS

Zenoh publisher QoS lives on the Zenoh `Topic` object (see [`zenohpubsub.py`](/packages/dimos-core/python/dimos/protocol/pubsub/impl/zenohpubsub.py#L49)):

```python skip
from dimos.core.transport import ZenohTransport
from dimos.protocol.pubsub.impl.zenohpubsub import Topic, ZenohQoS

blueprint = blueprint.transports(
    {("color_image", Image): ZenohTransport(Topic("dimos/color_image", Image, qos=ZenohQoS(reliability="best_effort", congestion_control="drop")))}
)
```

When the factory builds transports from the global switch, it applies defaults (`default_zenoh_qos` in [`transport_factory.py`](/packages/dimos-core/python/dimos/core/transport_factory.py#L97)):

* The agent channels (`human_input`, `agent`, `agent_idle`): reliable, block under congestion (never drop).
* `Image`/`PointCloud2` streams: best-effort, drop under congestion (latest wins).
* Everything else: zenoh defaults (reliable, drop under congestion).

## Benchmarks

Run the pubsub benchmarks directly:

```sh skip
uv run python -m dimos.protocol.pubsub.benchmarks.throughput
```

See the [benchmark guide](/packages/dimos-core/python/dimos/protocol/pubsub/benchmarks/README.md) for backend selection,
image compression comparisons, and blueprint replay measurements.

These historical results include the retired SHM backend. Current results depend on the
machine, payload size, transport settings, and installed backends.

![Historical pubsub benchmark results](../assets/pubsub_benchmark.png)

## Abstraction layers

<details>
<summary>Pikchr</summary>

```pikchr output=../assets/abstraction_layers.svg fold
color = white
fill = none
linewid = 0.5in
boxwid = 1.0in
boxht = 0.4in

# Boxes with labels
B: box "Blueprints" rad 10px
arrow
M: box "Modules" rad 5px
arrow
T: box "Transports" rad 5px
arrow
P: box "PubSub" rad 5px

# Descriptions below
text "robot configs" at B.s + (0.1, -0.2in)
text "camera, nav" at M.s + (0, -0.2in)
text "Zenoh, LCM, ROS" at T.s + (0, -0.2in)
text "pub/sub API" at P.s + (0, -0.2in)
```

</details>

![output](../assets/abstraction_layers.svg)

We’ll go through these layers top-down.

## Using transports with blueprints

See [Blueprints](/packages/dimos-core/docs/usage/blueprints.md) for the blueprint API.

In the blueprint's `.transports()` mapping, bind `(stream_name, msg_type)` to
`ROSTransport(topic, msg_type)`. Use the stream name after remapping and the
dimOS message type. All ports with that key share the binding. An `In` can
subscribe to the ROS 2 topic and an `Out` can publish to it. For example, the
[`unitree-go2-ros` blueprint](/packages/dimos-unitree/python/dimos/robot/unitree/go2/blueprints/smart/unitree_go2_ros.py)
uses `ROSTransport` for `lidar`, `global_map`, `odom` and `color_image` so you can view
those topics in RViz2. Other streams keep their existing transports.

Use a local ROS 2 installation with `rclpy` built for the
[same Python version as dimOS](/docs/requirements.md#hardware). Check that the matching
ROS message is importable. For `("color_image", Image)`, dimOS looks up
`sensor_msgs.msg.Image`.

If an input stays quiet, check the ROS 2 publisher's QoS. `ROSTransport`
subscriptions request `RELIABLE`, which a `BEST_EFFORT` publisher cannot offer.
Set the publisher to `RELIABLE` if possible. `ROSTransport` has no `qos`
argument. To keep the publisher on `BEST_EFFORT`, subscribe directly with
`DimosROS` using `ROSTopic(topic, msg_type, qos=profile)` and a `BEST_EFFORT` profile.

## Using transports with modules

Each **stream** on a module can use a different transport. Set `.transport` on the stream **before starting** modules.

The runnable example below uses a tiny synthetic image publisher instead of `WebcamModule` so it works without a webcam and in CI; the wiring is the same as with a real camera.

```python ansi=false
import time

import numpy as np
import reactivex as rx

from dimos.core.core import rpc
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.core.transport import LCMTransport
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat

class TickerCameraConfig(ModuleConfig):
    frequency_hz: float = 2.0

class TickerCameraModule(Module):
    """Publish synthetic frames so this example runs without a webcam."""

    config: TickerCameraConfig
    color_image: Out[Image]

    @rpc
    def start(self) -> None:
        super().start()

        def emit(_: int) -> None:
            img = Image.from_numpy(
                np.zeros((480, 640, 3), dtype=np.uint8),
                format=ImageFormat.RGB,
                frame_id="synthetic",
            )
            self.color_image.publish(img)

        period = 1.0 / max(self.config.frequency_hz, 0.1)
        self.register_disposable(rx.interval(period).subscribe(emit))

class ImageListener(Module):
    image: In[Image]

    async def handle_image(self, img: Image) -> None:
        print(f"Received: {img.shape}")

if __name__ == "__main__":
    # Start local cluster and deploy modules to separate processes
    dimos = ModuleCoordinator()
    dimos.start()

    camera = dimos.deploy(TickerCameraModule, frequency_hz=2.0)
    listener = dimos.deploy(ImageListener)

    # Choose a transport for the stream (example: LCM typed channel)
    camera.color_image.transport = LCMTransport("/camera/rgb", Image)

    # Connect listener input to camera output
    listener.image.connect(camera.color_image)

    dimos.start_all_modules()

    time.sleep(2)
    dimos.stop()
```

```results
12:36:05.648 [inf][ation/worker_manager_python.py] Worker pool started. n_workers=2
12:36:06.053 [inf][/coordination/python_worker.py] Deployed module. module=TickerCameraModule module_id=0 worker_id=0
12:36:06.159 [inf][/coordination/python_worker.py] Deployed module. module=ImageListener module_id=1 worker_id=1
12:36:08.283 [inf][dination/module_coordinator.py] Stopping module... module=imagelistener
12:36:08.284 [inf][dination/module_coordinator.py] Module stopped. module=imagelistener
12:36:08.285 [inf][dination/module_coordinator.py] Stopping module... module=tickercameramodule
12:36:08.334 [inf][dination/module_coordinator.py] Module stopped. module=tickercameramodule
12:36:08.335 [inf][ation/worker_manager_python.py] Shutting down all workers...
Received: (480, 640, 3)
Received: (480, 640, 3)
Received: (480, 640, 3)
Received: (480, 640, 3)
12:36:08.336 [inf][/coordination/python_worker.py] Worker stopping module... module=ImageListener module_id=1 worker_id=1
12:36:08.336 [inf][/coordination/python_worker.py] Worker module stopped. module=ImageListener module_id=1 worker_id=1
12:36:08.388 [inf][/coordination/python_worker.py] Worker stopping module... module=TickerCameraModule module_id=0 worker_id=0
12:36:08.388 [inf][/coordination/python_worker.py] Worker module stopped. module=TickerCameraModule module_id=0 worker_id=0
12:36:08.394 [inf][ation/worker_manager_python.py] All workers shut down
```

See [Modules](/packages/dimos-core/docs/usage/modules.md) for more on module architecture.

## Inspecting traffic (CLI)

`dimos spy` is the universal transport spy: one live view of every topic moving on every
dimOS pubsub transport (names, message rates, bandwidth, sizes, and liveness), whether the
system runs on LCM, Zenoh, or both.

```bash
dimos spy                     # everything, all transports
dimos spy --transport zenoh   # filter to one transport (repeatable flag)
dimos lcmspy                  # deprecated alias for: dimos spy --transport lcm
```

![dimos spy](../assets/lcmspy.png)

`dimos topic echo /topic` finds the typed channel for a topic name in the active domain and decodes automatically. On Zenoh the channel is a key like `dimos-domains/<domain_id>/topic/pkg.Msg` (or `dimos/topic/pkg.Msg` when `DIMOS_DOMAIN_ID=""`). On LCM it is `/topic#pkg.Msg`. The full channel is also accepted in place of the name.

```sh skip
Listening on /camera/rgb (inferring from typed Zenoh keys like 'dimos-domains/<domain_id>/camera/rgb/pkg.Msg')... (Ctrl+C to stop)
Image(shape=(480, 640, 3), format=RGB, dtype=uint8, dev=cpu, ts=2026-01-24 20:28:59)
```

## Implementing a transport

At the stream layer, a transport is implemented by subclassing `Transport` (see [`core/stream.py`](/packages/dimos-core/python/dimos/core/stream.py#L92)) and implementing:

* `broadcast(...)`
* `subscribe(...)`

Your `Transport.__init__` args can be anything meaningful for your backend:

* `(ip, port)`
* a Zenoh key expression
* a filesystem path
* a Redis channel

Encoding is an implementation detail, but we encourage using LCM-compatible message types when possible.

### Encoding helpers

Many of our message types provide `lcm_encode` / `lcm_decode` for compact, language-agnostic binary encoding (often faster than pickle). For details, see [LCM](/packages/dimos-core/docs/usage/lcm.md).

## PubSub transports

Even though transport can be anything (TCP connection, unix socket) for now all our transport backends implement the `PubSub` interface.

* `publish(topic, message)`
* `subscribe(topic, callback) -> unsubscribe`

```python
from dimos.protocol.pubsub.spec import PubSub
import inspect

print(inspect.getsource(PubSub.publish))
print(inspect.getsource(PubSub.subscribe))
```

```results
    @abstractmethod
    def publish(self, topic: TopicT, message: MsgT) -> None:
        """Publish a message to a topic."""
        ...

    @abstractmethod
    def subscribe(
        self, topic: TopicT, callback: Callable[[MsgT, TopicT], None]
    ) -> Callable[[], None]:
        """Subscribe to a topic with a callback. returns unsubscribe function

        The unsubscribe function must not block waiting for an in-flight
        callback (callers may hold an event loop the backend needs for
        progress), must be callable from within the callback itself, and once
        it returns no further deliveries start (a callback already executing
        may still complete).
        """
        ...
```

Topic/message types are flexible: bytes, JSON, or our ROS-compatible [LCM](/packages/dimos-core/docs/usage/lcm.md) types. We also have CBOR-encoded transports for Python values without an LCM form.

### LCM (UDP multicast)

LCM is UDP multicast. It’s very fast on a robot LAN, but it’s **best-effort** (packets can drop).
For local emission it autoconfigures system in a way in which it's more robust and faster then other more common protocols like ROS, DDS

```python
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.protocol.pubsub.impl.lcmpubsub import LCM, Topic

lcm = LCM()
lcm.start()

received = []
topic = Topic("/robot/velocity", Vector3)

lcm.subscribe(topic, lambda msg, t: received.append(msg))
lcm.publish(topic, Vector3(1.0, 0.0, 0.5))

import time
time.sleep(0.1)

print(f"Received velocity: x={received[0].x}, y={received[0].y}, z={received[0].z}")
lcm.stop()
```

```results
Received velocity: x=1.0, y=0.0, z=0.5
```

### Zenoh

See [Zenoh](#zenoh) for backend selection, connection settings, and per-topic QoS.

### DDS Transport

For Data Distribution Service (DDS), match the domain of the other participant.
In the dimOS 0.0.16.post1 wheel, `DDSConfig.domain_id` defaults to the integer `0`.
The wheel's global configuration has a `zenoh_domain` field and no `domain_id` field.

In checkouts that support `--domain-id`, `DDSConfig` derives its default from
`global_config.domain_id` at construction. If the ID is unset, dimOS derives it
from the machine ID and workspace directory. An explicitly empty ID (`--domain-id ""`)
selects unscoped DDS domain `0`. Decimal IDs `0` through `101` without leading zeros map directly,
and other IDs hash to `1..101`. To pin one stream, pass the integer explicitly,
e.g. `DDSTransport("sensors/temperature", SensorReading, domain_id=7)`.

```python skip session=dds_demo ansi=false
from dataclasses import dataclass
from cyclonedds.idl import IdlStruct

from dimos.protocol.pubsub.impl.ddspubsub import DDS, Topic

@dataclass
class SensorReading(IdlStruct):
    value: float

dds = DDS()
dds.start()

received = []
sensor_topic = Topic(name="sensors/temperature", data_type=SensorReading)

dds.subscribe(sensor_topic, lambda msg, t: received.append(msg))
dds.publish(sensor_topic, SensorReading(value=22.5))

import time
time.sleep(0.1)

print(f"Received: {received}")
dds.stop()
```

```results
Received: [SensorReading(value=22.5)]
```
## A minimal transport: `Memory`

The simplest toy backend is `Memory` (single process). Start from there when implementing a new pubsub backend.

```python
from dimos.protocol.pubsub.impl.memory import Memory

bus = Memory()
received = []

unsubscribe = bus.subscribe("sensor/data", lambda msg, topic: received.append(msg))

bus.publish("sensor/data", {"temperature": 22.5})
bus.publish("sensor/data", {"temperature": 23.0})

print(f"Received {len(received)} messages:")
for msg in received:
    print(f"  {msg}")

unsubscribe()
```

```results
Received 2 messages:
  {'temperature': 22.5}
  {'temperature': 23.0}
```

See [`pubsub/impl/memory.py`](/packages/dimos-core/python/dimos/protocol/pubsub/impl/memory.py) for the complete source.

## Encode/decode mixins

Transports often need to serialize messages before sending and deserialize after receiving.

`PubSubEncoderMixin` at [`pubsub/encoders.py`](/packages/dimos-core/python/dimos/protocol/pubsub/encoders.py#L42) provides a clean way to add encoding/decoding to any pubsub implementation.

### Available mixins

| Mixin                | Encoding        | Use case                           |
|----------------------|-----------------|------------------------------------|
| `CborEncoderMixin`   | CBOR            | Python values with their types kept (tuples, numpy, enums, dataclasses, messages); what RPC uses |
| `LCMEncoderMixin`    | LCM binary      | Cross-language (C/C++/Python/Go/…) |
| `JpegEncoderMixin`   | JPEG compressed | Image data, reduces bandwidth      |

`LCMEncoderMixin` is especially useful: you can use LCM message definitions with *any* transport (not just UDP multicast). See [LCM](/packages/dimos-core/docs/usage/lcm.md) for details.

### Creating a custom mixin

```python session=jsonencoder no-result
import json

from dimos.protocol.pubsub.encoders import PubSubEncoderMixin

class JsonEncoderMixin(PubSubEncoderMixin[str, dict, bytes]):
    def encode(self, msg: dict, topic: str) -> bytes:
        return json.dumps(msg).encode("utf-8")

    def decode(self, msg: bytes, topic: str) -> dict:
        return json.loads(msg.decode("utf-8"))
```

Combine with a pubsub implementation via multiple inheritance:

```python session=jsonencoder no-result
from dimos.protocol.pubsub.impl.memory import Memory

class MyJsonPubSub(JsonEncoderMixin, Memory):
    pass
```

Swap serialization by changing the mixin:

```python session=jsonencoder no-result
from dimos.protocol.pubsub.encoders import CborEncoderMixin
from dimos.protocol.pubsub.impl.memory import Memory

class MyCborPubSub(CborEncoderMixin, Memory):
    pass
```

## Testing

See [`pubsub/test_spec.py`](/packages/dimos-core/python/dimos/protocol/pubsub/test_spec.py) for the grid tests your new backend should pass.

Add performance comparisons to the cases in
[`benchmarks/cases.py`](/packages/dimos-core/python/dimos/protocol/pubsub/benchmarks/cases.py) and run the standalone
commands in the [benchmark guide](/packages/dimos-core/python/dimos/protocol/pubsub/benchmarks/README.md).

## Available transports

| Transport      | Use case                            | Cross-process | Network | Notes                                |
|----------------|-------------------------------------|---------------|---------|--------------------------------------|
| `Memory`       | Testing only, single process        | No            | No      | Minimal reference impl               |
| `LCM`          | Robot LAN broadcast (UDP multicast) | Yes           | Yes     | Best-effort; can drop packets on LAN |
| `Zenoh`        | Default stream transport            | Yes           | Opt-in  | Delivery depends on per-topic QoS |
| `ROS`          | ROS 2 topic communication           | Yes           | Yes     | Integrates with RViz/ROS tools       |
| `DDS`          | Cyclone DDS without ROS (WIP)       | Yes           | Yes     | WIP                                  |
