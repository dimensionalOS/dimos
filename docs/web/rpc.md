# Module RPC

A page can call a method of a running module and await its result:

```js
const path = await session.call("Navigator.plan_to", { x: 1.5 });
```

Every `@rpc` and `@skill` method works as it is written, except the [lifecycle methods](#which-methods-a-page-may-call). The page names it as `Instance.method`, sends plain data and gets plain data back. The robot decides which methods a page may call, and it checks every call itself. The same page code runs against a local relay, a relay on your LAN and a hosted relay, in Chromium and Firefox.

## Try it

This runs a mock arm with a local relay and serves a page that calls any method you type:

```bash
uv run dimos run coordinator-mock --local-relay --rpc-local --serve-dir web/examples/rpc
```

Enter `ControlCoordinator.list_joints` and press Call. The page is [`web/examples/rpc/index.html`](/web/examples/rpc/index.html#L39). It also puts the session on `globalThis`, so the browser console can call methods too: `await session.call("ControlCoordinator.list_tasks")`.

## Which methods a page may call

| | Declared (the default) | Local (`--rpc-local`) |
|---|---|---|
| Callable | the methods the blueprint lists | every `@rpc` and `@skill` of every module, except the lifecycle methods |
| Relay | any | one on the robot's own machine |
| Modules started later | callable when declared | callable |

**Declared.** List the methods in the blueprint with `cockpit(rpcs=[...])`. A declaration covers one method of one instance. The instance may start after the blueprint.

```python
from dimos.web.cockpit import Rpc, cockpit

blueprint = cockpit(rpcs=[Rpc("Navigator.plan_to"), Rpc("Navigator.cancel")])
print(blueprint.blueprints[0].kwargs["rpcs"])
```

```results
('Navigator.plan_to', 'Navigator.cancel')
```

**Local.** `--rpc-local` needs no declarations. The flag is the operator's consent: whoever can open a page on the robot's machine can then command every module. It only works with a relay on that machine (`--local-relay`, or a `--relay-url` on loopback). A run with `--rpc-local` against any other relay fails at start.

**Never callable.** The lifecycle methods are `build`, `start`, `stop`, `on_system_modules` and `on_system_modules_ready`. Only the coordinator calls them. `stop` does not stop the robot's motion: it shuts the module down, and a page could not start it again. `Rpc("Arm.stop")` is an error, and the bridge refuses such a call as `not_allowed` with `--rpc-local` too. To let a page end what a module is doing, give the module a method for it, such as `Navigator.cancel`.

Three parties check a call, and none trusts the one before it:

- The bridge keeps its own list and refuses anything else. It never trusts the page or the relay.
- The relay forwards only what the robot allowed. A relay that is not bound to loopback forwards only declared methods, whatever the robot's hello says.
- A call names the robot the page was watching. The relay refuses it when the page watches another robot by then (`robot_changed`), so a call never reaches a different robot.

## On a hosted or LAN relay

A hosted page connects with its viewer token and watches the robot ID registered with the relay.

```js
import { connect } from "https://relay.example.com/sdk.js";

const session = connect({ url: "https://relay.example.com", token });
await session.watch(robotId);
const path = await session.call("Navigator.plan_to", { x: 1.5 });
```

Such a relay only forwards the declared methods. With a certificate from a public authority the browsers need no setting. A relay on a LAN with a certificate of your own is the same case for the page. Each browser then needs the setting the [hosting guide](/docs/web/relay_hosting.md#lan-without-a-domain) names for a private certificate.

## Names

The name is `Instance.method`. The instance is the module's name in the running blueprint: its class name (`Navigator`), or the instance name when the blueprint gave one (`fleet/robot0/arm`). `dimos shell` lists the same names. The method is one of the module's `@rpc` or `@skill` methods. Names beginning with `_` are never callable.

## Listing the modules

A page does not need the names in advance. `Coordinator.list_modules` returns the running modules with the names of their methods, and every module describes its own methods:

```js
const modules = await session.call("Coordinator.list_modules");
// { Arm: ["get_config", "get_rpc_signatures", "move", ...], ... }
const signatures = await session.call("Arm.get_rpc_signatures");
// [{ name: "move", params: [{ name: "x", type_name: "float", ... }], return_type: "float", ... }, ...]
```

The bridge answers the listing itself. It is the one name that is not a module's, and nothing else of the coordinator is callable. The listing leaves out the lifecycle methods. The signatures include them. A module that starts later is in the next listing, so a page that waits for one asks again.

Both calls follow the access rules above. `--rpc-local` opens them. For any other relay the blueprint declares them: `Rpc("Coordinator.list_modules")`, and `Rpc("Arm.get_rpc_signatures")` for each module a page may ask.

## Arguments and results

`session.call(method, args)` takes an object that names the parameters, or an array in parameter order. A parameter you leave out takes its default.

```js
await session.call("Arm.move", { x: 0.4, speed: 0.1 });
await session.call("Arm.move", [0.4]);
```

The running module builds each argument from the type its method declares. A page value never names a type, so a page cannot make the robot build a class of its choosing. Results travel the other way by the same rules:

| Python | In the page |
|---|---|
| `None`, `bool`, `int`, `float`, `str` | `null`, boolean, number, string. An integer past 2^53 is a `bigint` |
| `bytes` | `Uint8Array` |
| `list`, `tuple`, `set`, `Sequence` | array |
| `dict`, `Mapping`, `TypedDict` | object |
| dataclass, pydantic model, `NamedTuple` | object with its fields |
| `Enum` | its value |
| `Literal[...]`, `X \| None`, other unions | the value |
| NumPy array | a typed array such as `Float32Array`. With more than one dimension `{ shape, data }` |
| message type (`Twist`, `PoseStamped`, `Image`) | object with its LCM fields |
| `Any` or no annotation | whatever the page sent |

A message has the same shape as on an `*.lcm.v1` channel, without the `*_length` fields:

```python
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.web.relay_bridge.rpc_codec import to_wire

print(to_wire(Twist([0.5, 0, 0], [0, 0, 1])))
```

```results
{'linear': {'x': 0.5, 'y': 0.0, 'z': 0.0}, 'angular': {'x': 0.0, 'y': 0.0, 'z': 1.0}}
```

A page may leave message fields out. They keep their zero value. An unknown field is an error.

Binary data stays binary in both directions. Nothing is base64. An `Image` arrives with its pixels as a `Uint8Array`, and the result of one call can go straight into another:

```js
const image = await session.call("Camera.capture");
// { header, height: 1080, width: 1920, encoding: "rgb8", step: 5760, data: Uint8Array(6220800) }
const boxes = await session.call("Detector.detect", { image });
```

A bad argument is rejected before the method runs, and the error names it:

```python
from dimos.web.relay_bridge.rpc_codec import WireError, binder

class Navigator:
    def plan_to(self, x: float, y: float = 0.0, frame: str = "map") -> bool: ...

bind = binder(Navigator.plan_to)
print(bind({"x": 1.5}))
for arguments in ({"x": "far"}, {"x": 1.5, "speed": 2}, {}):
    try:
        bind(arguments)
    except WireError as e:
        print(e)
```

```results
([], {'x': 1.5})
x: expected a number, got a string
speed: not a parameter
x: missing
```

Three things do not cross. A method that takes `*args` or `**kwargs` is rejected. A method that returns a generator fails, as it does between modules. And a parameter that needs a live object (a module reference, a transport) cannot be given a value, though the method's other parameters still work.

## Errors

A call resolves with the result, or rejects with an `RpcError`. Its `outcome` says whether the method ran, `code` is a stable reason and `message` is for people.

```js
try {
  await session.call("Arm.move", { x: 0.4 });
} catch (e) {
  if (e.outcome === "rejected") console.log("not run:", e.code, e.message);
  if (e.outcome === "failed") console.log("ran and failed:", e.message);
  if (e.outcome === "unknown") console.log("may have run: check before trying again");
}
```

| Outcome | Meaning | Codes |
|---|---|---|
| `rejected` | The method did not run. | From the page: `closed`, `not_connected`, `bad_method`, `not_serializable`, `too_large`. From the relay: `robot_changed`, `not_allowed`, `busy`. From the robot: `not_allowed`, `unknown_module`, `unknown_method`, `bad_argument`, `unavailable`, `busy`, `duplicate_request`, `internal` |
| `failed` | The method ran. It raised (`exception`, with the exception's type and message), or its result could not be sent (`result_unsupported`, `result_too_large`, `bad_result`). | |
| `unknown` | The method may have run. | `timeout`, `no_answer` (the module went away before it answered), `connection_lost`, `robot_disconnected`, `closed` |

A call is sent once and never sent again, by the SDK, the relay or the bridge. The bridge asks the module once too: when a module dies in the middle of a call, the page gets `no_answer` at once, and the call is not repeated when the module comes back. The same holds for a method that a native process serves (`@native_rpc`). After `unknown`, find out what happened before you repeat a command.

## Limits

- The arguments of a call are at most 16 MiB encoded, and so is its result. A 1080p RGB image is 6 MiB.
- A call ends after 120 s. The method itself is not cancelled.
- A robot serves 256 calls at once. One more is rejected as `busy`.
- A page sees a robot that leaves the relay at once: its calls end as `unknown`.

A small call takes under a millisecond on one machine. A large body costs its size: it is copied a fixed number of times and never encoded as text.

## How a call travels

All calls of a page share one stream to the relay, and all results one stream back. The relay keeps one stream of calls and one of results with each robot. A new call never opens a stream, so the count of calls does not matter. These streams are separate from the control stream, so a large body never delays a subscription or a teleop command.

What a call costs depends on the calls in flight, never on the calls made before it:

| Where | Held for a call in flight | Bound |
|---|---|---|
| Streams | nothing | four between a page and its robot, opened once per connection |
| Page | one entry and its timeout | removed when the call ends, at most 120 s later |
| Relay | a place in the page's count of calls to that robot. The id it forwards names the page the result goes to, and a result the page does not wait for is dropped | 64 MiB of calls waiting for a robot, then `busy`. 1024 results or 64 MiB waiting for a page, then that page is disconnected |
| Bridge | one entry and its timeout, plus results awaiting relay acknowledgement | 256 calls in flight. If another result would put unacknowledged bytes over 64 MiB, the bridge closes its relay connection and outstanding calls end as `unknown` |

So the millionth call costs what the first did.

On the robot the bridge finds the module through its coordinator and sends a single native RPC request. The worker converts the page's arguments against the deployed method's current signature and calls the method. The frames, stream layout and value encoding are on the [Wire protocol](/docs/web/protocol.md#module-rpc) page.
