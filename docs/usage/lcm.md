# LCM Messages

dimOS uses [LCM (Lightweight Communications and Marshalling)](https://github.com/lcm-proj/lcm) for inter-process communication on a local machine (similar to how ROS uses DDS). LCM is a simple [UDP multicast](https://lcm-proj.github.io/lcm/content/udp-multicast-protocol.html#lcm-udp-multicast-protocol-description) pubsub protocol with a straightforward [message definition language](https://lcm-proj.github.io/lcm/content/lcm-type-ref.html#lcm-type-specification-language).

The LCM project provides pubsub clients and code generators for many languages. For us the power of LCM is its message definition format, multi-language classes that encode themselves to a compact binary format. This means LCM messages can be sent over any transport (WebSocket, SSH, shared memory, etc.) between differnt programming languages.

Our messages are ported from ROS (they are structurally compatible in order to facilitate easy communication to ROS if needed)
The message definitions live in `packages/dimos-core/msgs/`. Building `dimos-core` (`uv sync`, `pip install`) runs [`packages/dimos-core/python/dimos/messages/generate_python.py`](/packages/dimos-core/python/dimos/messages/generate_python.py#L16) over them from its build hook, [`packages/dimos-core/python/hatch_build.py`](/packages/dimos-core/python/hatch_build.py). So `from dimos.msgs.raw.geometry_msgs.PoseStamped import PoseStamped` is the class generated from `packages/dimos-core/msgs/geometry_msgs/PoseStamped.lcm`. The classes are written to `packages/dimos-core/python/dimos/msgs/raw/`, which git ignores.

`uv sync` and `uv run` write the classes again when a `.lcm` file is added or edited. They do not notice a removed `.lcm` file or a deleted class. Run `uv sync --inexact --reinstall-package dimos-core` then.

A checkout from before the classes moved still holds them in `dimos/msgs/raw/`, which git ignores too. Delete that folder. Python imports from it as well, so a message type that was removed since stays importable.

Rust modules generate only the types they use, at compile time: `dimos_module::messages!(dir = "../../../../packages/dimos-core/msgs", geometry_msgs::PoseStamped, nav_msgs::Odometry);` at the crate root (`dir` is `packages/dimos-core/msgs` relative to the crate's `Cargo.toml`) gives `crate::lcm_msgs::geometry_msgs::PoseStamped` and so on (see [packages/dimos-core/crates](/packages/dimos-core/crates/README.md)).

A Rust module outside this repo can define its own messages too: put e.g. `package my_robot_msgs; struct Waypoint { std_msgs.Header header; double tolerance; }` in `msgs/Waypoint.lcm` next to its crate, and list the file in the same call, `dimos_module::messages!(dir = "../dimos/packages/dimos-core/msgs", geometry_msgs::Twist, "msgs/Waypoint.lcm");`, which gives `crate::lcm_msgs::my_robot_msgs::Waypoint`. Paths are relative to the crate's `Cargo.toml`, and its fields can use any dimos message (see [packages/dimos-core/crates](/packages/dimos-core/crates/README.md#your-own-messages)).

Our LCM implementation [outperformed ROS for most payload sizes in earlier local benchmarks](/docs/usage/transports/index.md#benchmarks).

## Native Modules

Given LCM is so portable, we can easily run dimos [Modules](/docs/usage/modules.md) written in [third party languages](/docs/usage/native_modules.md)

## Generated Messages

`dimos.msgs.raw` provides base message types that mirror [ROS message definitions](https://docs.ros.org/en/melodic/api/sensor_msgs/html/index.html):

```python session=lcm_demo ansi=false
from dimos.msgs.raw.geometry_msgs.Vector3 import Vector3 as LCMVector3
from dimos.msgs.raw.sensor_msgs.PointCloud2 import PointCloud2 as LCMPointCloud2

# LCM messages can encode to binary
msg = LCMVector3()
msg.x, msg.y, msg.z = 1.0, 2.0, 3.0

binary = msg.lcm_encode()
print(f"Encoded to {len(binary)} bytes: {binary.hex()}")

# And decode back
decoded = LCMVector3.lcm_decode(binary)
print(f"Decoded: x={decoded.x}, y={decoded.y}, z={decoded.z}")
```

```results
Encoded to 32 bytes: ae7e5fba5eeca11e3ff000000000000040000000000000004008000000000000
Decoded: x=1.0, y=2.0, z=3.0
```

## Dimos Message Overlays

Dimos subclasses the base LCM types to add Python-friendly features while preserving binary compatibility. For example, `dimos.msgs.geometry_msgs.Vector3` extends the LCM base with:

- Multiple constructor overloads (from tuples, numpy arrays, etc.)
- Math operations (`+`, `-`, `*`, `/`, dot product, cross product)
- Conversions to numpy, quaternions, etc.

```python session=lcm_demo ansi=false
from dimos.msgs.geometry_msgs.Vector3 import Vector3

# Rich constructors
v1 = Vector3(1, 2, 3)
v2 = Vector3([4, 5, 6])
v3 = Vector3(v1)  # copy

# Math operations
print(f"v1 + v2 = {(v1 + v2).to_tuple()}")
print(f"v1 dot v2 = {v1.dot(v2)}")
print(f"v1 x v2 = {v1.cross(v2).to_tuple()}")
print(f"|v1| = {v1.length():.3f}")

# Still encodes to LCM binary
binary = v1.lcm_encode()
print(f"LCM encoded: {len(binary)} bytes")
```

```results
v1 + v2 = (5.0, 7.0, 9.0)
v1 dot v2 = 32.0
v1 x v2 = (-3.0, 6.0, -3.0)
|v1| = 3.742
LCM encoded: 32 bytes
```

## PointCloud2 with Open3D

A more complex example is `PointCloud2`, which wraps Open3D point clouds while maintaining LCM binary compatibility:

```python session=lcm_demo ansi=false
import time

import numpy as np
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2

# Create from numpy
points = np.random.rand(100, 3).astype(np.float32)
pc = PointCloud2.from_numpy(points, frame_id="camera", timestamp=time.time())

print(f"PointCloud: {len(pc)} points, frame={pc.frame_id}")
print(f"Center: {pc.center}")

# Access as Open3D (for visualization, processing)
o3d_cloud = pc.pointcloud
print(f"Open3D type: {type(o3d_cloud).__name__}")

# Encode to LCM binary (for transport)
binary = pc.lcm_encode()
print(f"LCM encoded: {len(binary)} bytes")

# Decode back
pc2 = PointCloud2.lcm_decode(binary)
print(f"Decoded: {len(pc2)} points")
```

```results
PointCloud: 100 points, frame=camera
Center: ↘ Vector Vector([0.53349355 0.53453599 0.50321151])
Open3D type: PointCloud
LCM encoded: 1725 bytes
Decoded: 100 points
```

## Transport Independence

Since LCM messages encode to bytes, you can use them over any transport:

```python session=lcm_demo ansi=false
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.protocol.pubsub.impl.memory import Memory

# Same message works with any transport
msg = Vector3(1, 2, 3)

# In-memory (same process)
memory = Memory()
received = []
memory.subscribe("velocity", lambda m, t: received.append(m))
memory.publish("velocity", msg)
print(f"Memory transport: received {received[0]}")

# The LCM binary can also be sent raw over any byte-oriented channel
binary = msg.lcm_encode()
# send over WebSocket, Redis, TCP, file, etc.
decoded = Vector3.lcm_decode(binary)
print(f"Raw binary transport: decoded {decoded}")
```

```results
Memory transport: received ↘ Vector Vector([1. 2. 3.])
Raw binary transport: decoded ↘ Vector Vector([1. 2. 3.])
```

## Available Message Types

Dimos provides overlays for common message types:

| Package | Messages |
|---------|----------|
| `geometry_msgs` | `Vector3`, `Quaternion`, `Pose`, `Twist`, `Transform` |
| `sensor_msgs` | `Image`, `PointCloud2`, `CameraInfo`, `LaserScan` |
| `nav_msgs` | `Odometry`, `Path`, `OccupancyGrid` |
| `vision_msgs` | `Detection2D`, `Detection3D`, `BoundingBox2D` |

Base LCM types (without Dimos extensions) are available in `dimos.msgs.raw.*`.

## Creating Custom Message Types

To create a new message type:

1. Define the LCM message in `.lcm` format in `packages/dimos-core/msgs/<package>/<Type>.lcm` (or use an existing base type); `dimos.msgs.raw.<package>.<Type>` picks it up
2. Create a Python overlay that subclasses the LCM type
3. Add `lcm_encode()` and `lcm_decode()` methods if custom serialization is needed

See [`msgs/sensor_msgs/PointCloud2.py`](/packages/dimos-core/python/dimos/msgs/sensor_msgs/PointCloud2.py) and [`msgs/geometry_msgs/Vector3.py`](/packages/dimos-core/python/dimos/msgs/geometry_msgs/Vector3.py) for examples.
