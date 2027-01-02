# dimOS Modules

Modules are subsystems on a robot that operate autonomously and communicate with other subsystems using standardized messages.

Some examples of modules are:

- Webcam (outputs image)
- Navigation (inputs a map and a target, outputs a path)
- Detection (takes an image and a vision model like D-FINE, outputs a stream of detections)

Below is an example of a structure for controlling a robot. Black blocks represent modules, and colored lines are connections and message types. It's okay if this doesn't make sense now. It will by the end of this document.

> **Prerequisite:** Blueprint visualization (both SVG export and the Rerun Graph tab) requires Graphviz:
> ```bash
> sudo apt install graphviz   # Ubuntu/Debian
> brew install graphviz        # macOS
> ```

```python skip output=assets/go2_nav.svg
from dimos.core.introspection.svg import to_svg
from dimos.robot.unitree.go2.blueprints.smart.unitree_go2 import unitree_go2

to_svg(unitree_go2, "assets/go2_nav.svg")
```
![output](assets/go2_nav.svg)

## Camera Module

Let's learn how to build stuff like the above, starting with a simple camera module.

```python skip session=camera_module_demo output=assets/camera_module.svg
from dimos.hardware.sensors.camera.module import WebcamModule
from dimos.core.introspection.svg import to_svg
to_svg(WebcamModule.module_info(), "assets/camera_module.svg")
```

We can also print Module I/O quickly to the console via the `.io()` call. We will do this from now on.

```python session=camera_module_demo ansi=false
from dimos.hardware.sensors.camera.module import WebcamModule

print(WebcamModule.io())
```

```results
┌┴─────────────┐
│ WebcamModule │
└┬─────────────┘
 ├─ color_image: Image
 ├─ camera_info: CameraInfo
 ├─ tf: TFMessage
```

We can see that the camera module outputs two streams:

- `color_image` with [sensor_msgs.Image](https://docs.ros.org/en/melodic/api/sensor_msgs/html/msg/Image.html) type
- `camera_info` with [sensor_msgs.CameraInfo](https://docs.ros.org/en/melodic/api/sensor_msgs/html/msg/CameraInfo.html) type

Every module also has the lifecycle RPCs `start()` and `stop()`; `io()` leaves those out.

Camera observation as an agentic [skill](/packages/dimos-core/docs/usage/blueprints.md#defining-skills) is provided separately by the reusable `ObserveSkill` container (`dimos/agents/skills/observe_skill.py`), which subscribes to `color_image` and can be added to any blueprint (more on skills in the Blueprints guide).

We can start this module and explore the output of its streams in real time (this will use your webcam).

```python skip session=camera_module_demo ansi=false
import time

camera = WebcamModule()
camera.start()
# Now this module runs in our main loop in a thread. We can observe its outputs.

print(camera.color_image)

camera.color_image.subscribe(print)
time.sleep(0.5)
camera.stop()
```

```results
Out color_image[Image] @ WebcamModule
Image(shape=(480, 640, 3), format=RGB, dtype=uint8, dev=cpu, ts=2025-12-31 15:54:16)
Image(shape=(480, 640, 3), format=RGB, dtype=uint8, dev=cpu, ts=2025-12-31 15:54:16)
Image(shape=(480, 640, 3), format=RGB, dtype=uint8, dev=cpu, ts=2025-12-31 15:54:17)
Image(shape=(480, 640, 3), format=RGB, dtype=uint8, dev=cpu, ts=2025-12-31 15:54:17)
Image(shape=(480, 640, 3), format=RGB, dtype=uint8, dev=cpu, ts=2025-12-31 15:54:17)
Image(shape=(480, 640, 3), format=RGB, dtype=uint8, dev=cpu, ts=2025-12-31 15:54:17)
Image(shape=(480, 640, 3), format=RGB, dtype=uint8, dev=cpu, ts=2025-12-31 15:54:17)
Image(shape=(480, 640, 3), format=RGB, dtype=uint8, dev=cpu, ts=2025-12-31 15:54:17)
Image(shape=(480, 640, 3), format=RGB, dtype=uint8, dev=cpu, ts=2025-12-31 15:54:17)
Image(shape=(480, 640, 3), format=RGB, dtype=uint8, dev=cpu, ts=2025-12-31 15:54:17)
```

## Connecting modules

Let's load a standard 2D detector module and hook it up to a camera.

```python skip ansi=false session=detection_module
from dimos.perception.detection.module2D import Detection2DModule
print(Detection2DModule.io())
```

```results
 ├─ color_image: Image
 ├─ tf: TFMessage
┌┴──────────────────┐
│ Detection2DModule │
└┬──────────────────┘
 ├─ tf: TFMessage
 ├─ detections: Detection2DArray
 ├─ detected_image_0: Image
 ├─ detected_image_1: Image
 ├─ detected_image_2: Image
 │
 ├─ RPC get_config() -> dict
```

{/* TODO: add easy way to print config */}

The detector takes images on a stream and needs the camera's `CameraInfo` at construction. The webcam publishes its configured intrinsics, or a nominal pinhole model based on frame size. Both camera examples use `dimos-hardware`, `dimos-perception`, and `dimos-models`, included by `uv sync` in a checkout. The default D-FINE detector downloads its weights from Hugging Face on first use and counts objects across all detected classes. The camera forwards images through the detector input's in-memory LCM transport.

To try either camera example with recorded video, replace `WebcamModule()` with `WebcamModule(hardware={"camera_index": "/path/to/video.mp4"})`. Use a video long enough for the model to load and process frames.

```python skip ansi=false
from dimos.core.transport import LCMTransport
from dimos.hardware.sensors.camera.module import WebcamModule
from dimos.msgs.sensor_msgs.Image import Image
from dimos.perception.detection.module2D import Detection2DModule

camera = WebcamModule()
detector = None
try:
    camera.start()
    detector = Detection2DModule(camera_info=camera.camera_info.get_next())
    detector.color_image.transport = LCMTransport("/camera/rgb", Image, url="memq://")
    detector.color_image.connect(camera.color_image)
    detector.start()
    result = detector.detections.get_next(timeout=30)
    print("Objects detected:", result.detections_length)
finally:
    camera.stop()
    if detector is not None:
        detector.stop()
```

## Distributed Execution

As we build module structures, we'll quickly want to utilize all cores on the machine (which Python doesn't allow as a single process) and potentially distribute modules across machines or even the internet.

For this, we use `dimos.core` and dimOS transport protocols.

Defining message exchange protocols and message types also gives us the ability to write models in faster languages.

### Dedicated workers

By default the coordinator assigns modules to worker processes by least-load, so multiple modules share a worker. Heavy modules (robot connections, voxel mappers) should run alone so they don't contend with anything else for CPU or the GIL. Set `dedicated_worker = True` on the class and the coordinator will give that module a worker process to itself.

```python
from dimos.core.module import Module


class HeavyModule(Module):
    dedicated_worker = True
```

If declaring dedicated modules would push the pool past half-dedicated, the coordinator auto-grows it so non-dedicated workers always at least match the dedicated count.

## Sync input handlers

If you don't need an asyncio loop, subscribe to your `In[T]` streams from `start()` and register the unsubscribe with `register_disposable` so cleanup happens automatically at `stop()`.

```python
from reactivex.disposable import Disposable

from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.stream import In
from dimos.msgs.std_msgs.Int32 import Int32


class Counter(Module):
    value: In[Int32]

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self._total = 0

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(Disposable(self.value.subscribe(self._on_value)))

    def _on_value(self, msg: Int32) -> None:
        self._total += msg.data
```

`In.subscribe(cb)` returns an *unsubscribe function*, not a `DisposableBase`. Wrap it in `Disposable(...)` so `register_disposable` can dispose it on `stop()`. Without this, your handler keeps running after `stop()` and tests will fail thread-leak checks.

The callback runs on whatever thread emits the message, so guard mutable state with a lock if multiple inputs share it.

A callback that raises is called again for the next message. The exception is written to the log as a `Callback raised` record, with the module, the stream and the traceback. A callback that keeps raising gets one record every 5 seconds, with the number of failures since the record before it.

## Triggering side effects via Specs

A common pattern is "subscribe to a stream, react by calling another module". Declare the other module's protocol as a `Spec` field (single-underscore, private). The coordinator binds the proxy at deploy time, so handlers can call it directly with no extra wiring:

```python
from typing import Protocol

from reactivex.disposable import Disposable

from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.stream import In
from dimos.msgs.std_msgs.Int32 import Int32
from dimos.spec.utils import Spec


class NotifierSpec(Spec, Protocol):
    def notify(self, text: str) -> None: ...


class Watchdog(Module):
    value: In[Int32]

    _notifier: NotifierSpec

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(Disposable(self.value.subscribe(self._on_value)))

    def _on_value(self, msg: Int32) -> None:
        if msg.data > 100:
            self._notifier.notify(f"value={msg.data}")
```

The Spec must match the target module's `@rpc` signatures. Sync and async are interchangeable (see [Async modules](#async-modules-lock-free-state)).

To deploy `Watchdog`, add `Watchdog.blueprint()` to an existing blueprint's `autoconnect(...)` chain. The coordinator matches `Out[T]` to `In[T]` by name across the union of modules, and resolves `_notifier: NotifierSpec` to whichever module in the blueprint implements `notify`. No manual wiring required.

## Testing modules

Mock spec dependencies (anything typed `: SomeSpec`) after construction, since the framework normally wires them at deploy time:

```python skip
@pytest.fixture()
def module(mocker):
    m = MyModule(step=10)
    m._speak_skill = mocker.MagicMock()
    yield m
    m.stop()  # required: cleans up the per-instance asyncio loop and thread
```

The `m.stop()` in teardown matters. The test session-wide thread-leak detector will fail the test otherwise, even if your test body never started any threads.

## Restarting a module

While iterating on a module it's often convenient to edit its source file
and pick up the changes without tearing down the whole coordinator. The
`restart_module` call stops a single deployed module, reloads its source
via `importlib.reload`, then redeploys it onto a fresh worker process while
keeping its stream transports and reconnecting any other modules that held
a reference to it.

Save the `Counter` from [Sync input handlers](#sync-input-handlers) in `counter.py`,
then run this script from the same directory:

```python skip
from counter import Counter
from dimos.core.coordination.module_coordinator import ModuleCoordinator

if __name__ == "__main__":
    coordinator = ModuleCoordinator.build(Counter.blueprint())
    try:
        input("Edit counter.py and press Enter to reload it: ")
        coordinator.restart_module(Counter)
    finally:
        coordinator.stop()
```

## Following other modules

Every module publishes events about itself, and any module can follow them with `watch_modules`. A module reacts to each module as it comes and goes, also to those loaded later.

| Event | Published when |
| --- | --- |
| `module_started` | `start()` returned. |
| `module_ready` | Other modules can use it. This follows `module_started` at once unless the class sets `ready_when_started = False` and calls `announce_ready()` itself. A module may say it again when what it offers has changed. |
| `module_stopped` | The module stopped. A module that crashed does not say it. |
| `module_crashed` | `start()` raised (with the error and traceback), or the module's process died. |

```python skip
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.module_events import ModuleEvent


class Fleet(Module):
    @rpc
    def start(self) -> None:
        super().start()
        self._planners = {}
        self.watch_modules(self._on_module_event)

    def _on_module_event(self, event: ModuleEvent) -> None:
        if event.event == "module_started" and "plan_to_pose" in event.rpcs:
            self._planners[event.name] = self.module_client(event)
        elif event.gone:
            self._planners.pop(event.name, None)
```

The callback first gets the events of the modules that already run. All calls come on one thread, so it may block. `event.name` is the module's deployed name, `event.rpc_name` its RPC address, `event.rpcs` its RPC names and `event.skills` its skills. `module_client(event)` gives a client for those RPCs.

`watch_modules(callback, rpc_name)` follows one module by its RPC address, for example a module reference's `remote_name`. That module may run under another coordinator.

To wait for the whole deployment, use `when_modules_started`. The coordinator tells each module the names it is deployed with in `config.deployed_modules`, and the callback comes once every one of them has published `module_started`. `ReplayModule` starts its clock this way, so every subscriber is listening for the first frame.

```python skip
class Player(Module):
    @rpc
    def start(self) -> None:
        super().start()
        self.when_modules_started(self._play)
```

The events travel on Zenoh under `<prefix>module_events/<rpc address>` as CBOR maps, whatever transport the streams use. Every event carries all of the module's metadata, and Zenoh keeps the last one while the module is up. A late watcher gets a `module_started` made from it, then a `module_ready` if the module is ready. A process outside the stack can follow the events with `ModuleEventWatcher` from `dimos.core.module_events`. The `start` RPC publishes them, which is how a coordinator starts a module. A module that a script starts with `module.start()` publishes none.

## Async modules (lock-free state)

Modules contain a per-instance asyncio loop on a daemon thread (`self._loop`). It is possible to write modules using only `async def` methods so that everything runs on the same thread and you don't need to use locks. The module's auto-bound input handlers, async `@rpc` methods, and `process_observable` callbacks all run on `self._loop`, and each handler subscription is serialized through a dedicated dispatcher task.

### Auto-bound input handlers

For every declared `x: In[T]`, if the module defines `async def handle_x(self, msg: T)`, the handler is automatically subscribed at `start()` and dispatched onto `self._loop`. Subscriptions are cleaned up at `stop()`.

```python
from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.msgs.geometry_msgs.PointStamped import PointStamped
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.navigation.spec import NO_HEADING

class MovementManager(Module):
    clicked_point: In[PointStamped]
    nav_cmd_vel: In[Twist]
    tele_cmd_vel: In[Twist]

    cmd_vel: Out[Twist]
    goal: Out[PoseStamped]

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        # No lock needed. `_teleop_active` is only mutated on `self._loop`.
        self._teleop_active = False

    async def handle_clicked_point(self, msg: PointStamped) -> None:
        self.goal.publish(
            PoseStamped(
                ts=msg.ts,
                frame_id=msg.frame_id,
                position=[msg.x, msg.y, msg.z],
                orientation=NO_HEADING,
            )
        )

    async def handle_nav_cmd_vel(self, msg: Twist) -> None:
        if not self._teleop_active:
            self.cmd_vel.publish(msg)

    async def handle_tele_cmd_vel(self, msg: Twist) -> None:
        self._teleop_active = True
        self.cmd_vel.publish(msg)
```

Each handler runs in a per-handler dispatcher task on `self._loop`. Handlers are serialized: only one invocation of `handle_x` runs at a time. If messages arrive faster than the handler can process them, intermediate messages are dropped. Only the most recent unprocessed message is kept (LATEST policy). The handler is guaranteed to eventually run with the most recently published value.

### Async `@rpc` methods

`@rpc` works on both sync and `async def` methods. When applied to an async method, the call site dispatches automatically:

- From another thread (the RPC dispatcher, sync test code, a sync `@rpc` on the same module), the call blocks until the coroutine completes on `self._loop`.
- From inside the loop (another async `@rpc`, a `handle_*`, or a `process_observable` callback), it returns the coroutine so the caller can `await` it.

```python
from dimos.core.core import rpc
from dimos.core.module import Module

class NameModule(Module):
    @rpc
    async def say_hello(self, name: str) -> str:
        return f"Hello {name}, from {self._my_name}"

    @rpc
    async def set_my_name(self, new_name: str) -> None:
        self._my_name = new_name
```

Async and sync `@rpc` methods are interchangeable for cross-module linking. Both are discovered via `Module.rpcs` and served through the same RPC machinery. A module ref or RPC client doesn't care whether the underlying method is sync or async.

When the consumer types a module ref using a Spec that declares `async def`, the proxy automatically exposes those methods as awaitables: `await self._name_module.say_hello(name)`.

```python
from typing import Protocol

from dimos.core.module import Module
from dimos.spec.utils import Spec

class NameSpec(Spec, Protocol):
    async def say_hello(self, name: str) -> str: ...
    async def set_my_name(self, new_name: str) -> None: ...

class StartModule(Module):
    _name_module: NameSpec

    async def code(self) -> None:
        await self._name_module.set_my_name("John")
        print(await self._name_module.say_hello("Bill"))
```

`NameModule` is async. But if you need to call it from a sync module, you just need to create a `SyncNameSpec`:

```python
from typing import Protocol

from dimos.spec.utils import Spec

class SyncNameSpec(Spec, Protocol):
    def say_hello(self, name: str) -> str: ...
    def set_my_name(self, new_name: str) -> None: ...
```

This will match with `NameModule`. You can call it synchronously from your module, but it will run in the `self._loop` async loop in the `NameModule` module.

The reverse is also true: you can call a sync module from async code.

### `spawn`: schedule a long-running coroutine from sync code

When you need to start a long-running async task from `start()` (e.g., a timer loop), use `self.spawn(coro)` instead of `asyncio.run_coroutine_threadsafe(coro, self._loop)`. The helper wires up a done-callback that surfaces unhandled exceptions to the module logger. bare `run_coroutine_threadsafe` silently stores the exception on the returned Future, where it disappears unless the user remembers to read `.result()`.

```python
import asyncio

from dimos.core.core import rpc
from dimos.core.module import Module

class TimerExample(Module):
    @rpc
    def start(self) -> None:
        super().start()
        self._timer_future = self.spawn(self._timer_loop())

    async def _timer_loop(self) -> None:
        while True:
            await asyncio.sleep(1.0)
            ...

    @rpc
    def stop(self) -> None:
        if self._timer_future is not None:
            self._timer_future.cancel()
        super().stop()
```

### `process_observable`: async subscriptions to arbitrary observables

Sometimes you have rxpy observables which you need to run inside `self._loop`. You can do this with `self.process_observable(observable, async_handler)` .

```python skip
@rpc
def start(self) -> None:
    super().start()
    fast = self.foo.observable().pipe(ops.filter(lambda v: v > threshold))
    self.process_observable(fast, self._on_fast_foo)

async def _on_fast_foo(self, v: int) -> None:
    ...
```

### `main()`: combined setup/teardown

When a module owns a resource that needs construction at startup *and* explicit cleanup at shutdown, define `async def main(self)` as an **async generator with exactly one `yield`**. Code before `yield` runs at `start()`, code after `yield` runs at `stop()`.

```python
from collections.abc import AsyncIterator
from typing import Any

from dimos.core.module import Module

def create(name: str) -> Any:
    del name
    class _Model:
        def stop(self) -> None:
            pass

    return _Model()

class PersonFollowSkillContainer(Module):
    async def main(self) -> AsyncIterator[None]:
        # setup
        self._vl_model = create("qwen")

        yield

        # teardown
        self._vl_model.stop()
```

Compared to splitting the same work across `__init__` / `start()` / `stop()`, `main()` keeps the construction-and-destruction of each resource visually adjacent.

## Blueprints

A blueprint is a predefined structure of interconnected modules. You can include blueprints or modules in new blueprints.

A basic Unitree Go2 blueprint looks like what we saw before.

```python skip session=blueprints output=assets/go2_agentic.svg
from dimos.core.introspection.svg import to_svg
from dimos.robot.unitree.go2.blueprints.agentic.unitree_go2_agentic import unitree_go2_agentic

to_svg(unitree_go2_agentic, "assets/go2_agentic.svg")
```

![output](assets/go2_agentic.svg)

To see more information on how to use Blueprints, see [Blueprints](/packages/dimos-core/docs/usage/blueprints.md).

## Low level manual plumbing

Most of the time this is a bad idea, but you can peak behind blueprints, autoconnect etc, and deal with pubsub directly at lower and lower layers of abstraction

### Connecting via transports

`.connect` wires two modules living in the same process. Alternatively, you can assign a **transport** a typed pub/sub channel such as LCM or Zenoh. The modules never hold a reference to each other, so they can run as separate scripts.

`camera_script.py`:

```python skip
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.core.transport import LCMTransport
from dimos.hardware.sensors.camera.module import WebcamModule
from dimos.msgs.sensor_msgs.Image import Image

camera = WebcamModule()
camera.color_image.transport = LCMTransport("/camera/rgb", Image)
camera.camera_info.transport = LCMTransport("/camera/info", CameraInfo)

with camera:
    input("Camera is publishing. Press Enter to stop.\n")
```

Leave the camera script running while `detector_script.py` receives its metadata and images.

```python skip
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.core.transport import LCMTransport
from dimos.msgs.sensor_msgs.Image import Image
from dimos.perception.detection.module2D import Detection2DModule

with LCMTransport("/camera/info", CameraInfo) as metadata:
    camera_info = metadata.get_next(timeout=10)

detector = Detection2DModule(camera_info=camera_info)
detector.color_image.transport = LCMTransport("/camera/rgb", Image)

with detector:
    for _ in range(3):
        result = detector.detections.get_next(timeout=30)
        print("Objects detected:", result.detections_length)
```

Run each script in its own terminal. Once both are running, the detector prints a count for each frame it processes. Both scripts use `LCMTransport("/camera/rgb", Image)`, which maps to the typed channel `/camera/rgb#sensor_msgs.Image`. To inspect the images in a third terminal, run `dimos --transport lcm topic echo /camera/rgb`.

Available transports live in `dimos.core.transport` (`ZenohTransport`, `LCMTransport`, `ROSTransport`, ...); see [Transports](/packages/dimos-core/docs/usage/transports/index.md) for choosing between them.

### Raw transports (no modules)

A transport works on its own. This script subscribes before publishing and prints the message it receives:

```python
from queue import Queue

from dimos.core.transport import LCMTransport
from dimos.msgs.std_msgs.String import String

received: Queue[String] = Queue()
with LCMTransport("/chat", String) as chat:
    unsubscribe = chat.subscribe(received.put)
    try:
        chat.publish(String(data="hello"))
        print(received.get(timeout=10).data)
    finally:
        unsubscribe()
```

For a one-shot listener, call `chat.get_next()` before another process publishes its message.

Any other script (or module stream) on the same channel sees the traffic. This is handy for quick probes and debug scripts. For a robot system, prefer modules so the streams show up in blueprints and introspection.

### Dynamic streams

Our system is very flexible, but this is dangerous as you lose essentially all support above pubsub. Autoconnect, blueprints, configuration support (dimos --transport=...) etc

Streams don't have to be class annotations, a module can grow inputs and outputs at runtime, and they can even be attached externally.
Construct the stream and assign it as an attribute.

module has `inputs`/`outputs`/`io()` attributes and is a ble to discover streams attached.

```python ansi=false
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.core.transport import LCMTransport
from dimos.msgs.std_msgs.String import String

class Dyn(Module):
    @rpc
    def start(self) -> None:
        super().start()
        # module can add a random input
        self.echo = In(String, "echo", m)
        print("Externally attached output:", self.words)

m = Dyn()

m.words = Out(String, "words", m)
m.start()


m.words.transport = LCMTransport("/words", String)
m.echo.transport = LCMTransport("/words", String)


print("\nInputs:")
print(m.inputs)
print(m.inputs['echo'])
print("\nOutputs:")
print(m.outputs)
print(m.outputs['words'])

print("\Send/Receive Test:")

# we can subscribe to topics from anywhere also
m.echo.subscribe(print)
m.words.publish(String(data="loopback over LCM"))

```

```results
Externally attached output: Out words[String] @ Dyn

Inputs:
{'echo': <dimos.core.stream.In object at 0x7f03b4bb32c0>}
In echo[String] @ Dyn via LCMTransport(/words#std_msgs.String)

Outputs:
{'words': <dimos.core.stream.Out object at 0x7f03b4b7f860>}
Out words[String] @ Dyn via LCMTransport(/words#std_msgs.String)
\Send/Receive Test:
<dimos.msgs.std_msgs.String.String object at 0x7f03eb2d10d0>
```
