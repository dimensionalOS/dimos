# Native Modules

Prerequisite for this is to understand dimOS [Modules](/packages/dimos-core/docs/usage/modules.md) and [Blueprints](/packages/dimos-core/docs/usage/blueprints.md).

Native modules let you wrap **any executable** as a first-class dimOS module, given it speaks LCM or zenoh.

Python will handle blueprint wiring, lifecycle, and logging. Native binary handles the actual computation, publishing and subscribing directly on the transport.

Python module **never touches the pubsub data**. It just passes configuration and the topics to use via CLI args to your executable.

To learn how to communicate with the rest of dimOS over LCM, read our [LCM intro](/packages/dimos-core/docs/usage/lcm.md).

An experimental Python runtime with an isolated dependency environment is
available in [`dimos/experimental/isolated_python/README.md`](/packages/dimos-core/python/dimos/experimental/isolated_python/README.md).

## Defining a native module

Python side native module is just a definition of a **config** dataclass and **module** class specifying pubsub I/O.

Both the config dataclass and pubsub topics get converted to CLI args passed down to your executable once the module is started.

```python no-result session=nativemodule
from dimos.core.stream import Out
from dimos.core.transport import LCMTransport
from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.sensor_msgs.Imu import Imu
import time

class MyLidarConfig(NativeModuleConfig):
    executable: str = "./build/my_lidar"
    host_ip: str = "192.168.1.5"
    frequency: float = 10.0

class MyLidar(NativeModule):
    config: MyLidarConfig
    pointcloud: Out[PointCloud2]
    imu: Out[Imu]

```

That's it. `MyLidar` is a full dimOS module. You can use it with `autoconnect`, blueprints, transport overrides, and specs. Once this module is started, your `./build/my_lidar` will get called with specific CLI args.

## How it works

When `start()` is called, NativeModule:

1. **Builds the executable** if it doesn't exist and `build_command` is set.
2. **Collects topics** from blueprint-assigned transports on each declared port.
3. **Builds the command line**: `<executable> --<port> <topic> ... --<config_field> <value> ...`
4. **Launches the subprocess** with `Popen`, piping stdout/stderr.
5. **Starts a watchdog** thread that calls `stop()` if the process crashes.

With LCM selected for the example above, the launched command would look like:

```sh skip
./build/my_lidar \
    --pointcloud '/pointcloud#sensor_msgs.PointCloud2' \
    --imu '/imu#sensor_msgs.Imu' \
    --host_ip 192.168.1.5 \
    --frequency 10.0
```

```python ansi=false session=nativemodule skip
mylidar = MyLidar()
mylidar.pointcloud.transport = LCMTransport("/lidar", PointCloud2)
mylidar.imu.transport = LCMTransport("/imu", Imu)
mylidar.start()
```

```results
2026-02-14T11:22:12.123963Z [info     ] Starting native process   [dimos/core/native_module.py] cmd='./build/my_lidar --pointcloud /lidar#sensor_msgs.PointCloud2 --imu /imu#sensor_msgs.Imu --host_ip 192.168.1.5 --frequency 10.0' cwd=/home/lesh/coding/dimos/docs/usage/build
```

LCM topic strings use the format `/<name>#<msg_type>`, matching Python `LCMTransport` subscribers (with `LCM_DEFAULT_URL` scoped to the active domain). With the default Zenoh transport, topics use `dimos-domains/<domain_id>/<name>/<msg_type>` (or `dimos/<name>/<msg_type>` when `DIMOS_DOMAIN_ID=""`). The native binary must support the selected transport and publish on the assigned topics.

When `stop()` is called, the process receives SIGTERM. If it doesn't exit within `shutdown_timeout` seconds (default 2), it gets SIGKILL.

## Config

`NativeModuleConfig` extends `ModuleConfig` with subprocess fields:

| Field              | Type             | Default       | Description                                                 |
|--------------------|------------------|---------------|-------------------------------------------------------------|
| `source_dir` | `str \| None` | `None` | Build directory relative to the shared project checkout; required for source builds |
| `executable` | `str` | *(required)* | Source mode: relative to `source_dir`, inside the checkout. External mode: supplied binary path |
| `build_command`    | `str \| None`    | `None`        | Shell command to run if executable is missing (auto-build)  |
| `extra_args`       | `list[str]`      | `[]`          | Additional CLI arguments appended after auto-generated ones |
| `extra_env`        | `dict[str, str]` | `{}`          | Extra environment variables for the subprocess              |
| `shutdown_timeout` | `float`          | `2.0`         | Seconds to wait for SIGTERM before SIGKILL                  |
| `log_format`       | `LogFormat`      | `JSON`        | How to parse subprocess output (`TEXT` or `JSON`)           |
| `cli_exclude`      | `frozenset[str]` | `frozenset()` | Config fields to skip when generating CLI args              |

### Auto CLI arg generation

Any field you add to your config subclass automatically becomes a `--name value` CLI arg. Fields from `NativeModuleConfig` itself (like `executable`, `extra_args`, `source_dir`) are **not** passed. They're for Python-side orchestration only.

```python skip
from pydantic import Field

class MyConfig(NativeModuleConfig):
    executable: str = "./build/my_module" # relative or absolute path to your executable
    host_ip: str = "192.168.1.5"     # becomes --host_ip 192.168.1.5
    frequency: float = 10.0           # becomes --frequency 10.0
    enable_imu: bool = True           # becomes --enable_imu true
    filters: list[str] = Field(default_factory=lambda: ["a", "b"])  # becomes --filters a,b
```

- `None` values are skipped.
- Booleans are lowercased (`true`/`false`).
- Lists are comma-joined.

### Excluding fields

If a config field shouldn't be a CLI arg, add it to `cli_exclude`:

```python skip
class MyNativeConfig(NativeModuleConfig):
    executable: str = "./build/my_native"
    acc_cov: float = 1.0                                  # rendered into a config file, not a CLI arg
    config_path: str | None = None                        # set at start() to the generated file
    cli_exclude: frozenset[str] = frozenset({"acc_cov"})  # only config_path is passed
```

## Using with blueprints

Native modules work with `autoconnect` exactly like Python modules:

```python skip
from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.module import Module
from dimos.core.stream import In

class PointCloudConsumer(Module):
    pointcloud: In[PointCloud2]
    imu: In[Imu]

blueprint = autoconnect(
    MyLidar.blueprint(host_ip="192.168.1.10"),
    PointCloudConsumer.blueprint(),
)

# Workers import this script again, so build under the __main__ guard
if __name__ == "__main__":
    ModuleCoordinator.build(blueprint).loop()
```

`autoconnect` matches ports by `(name, type)`, assigns topics on the active transport (Zenoh by default), and passes them to the native binary as CLI args. You can override transports as usual:

```python skip
blueprint = autoconnect(
    MyLidar.blueprint(),
    PointCloudConsumer.blueprint(),
).transports({
    ("pointcloud", PointCloud2): LCMTransport("/my/custom/lidar", PointCloud2),
})
```

## Logging

NativeModule pipes subprocess stdout and stderr through structlog:

- **stdout** is logged at `info` level.
- **stderr** is logged at `warning` level.

### JSON log format

`log_format` defaults to `LogFormat.JSON`, for binaries that output structured JSON lines. Set `LogFormat.TEXT` for plain-text output:

```python skip
from dimos.core.native_module import LogFormat, NativeModuleConfig

class MyConfig(NativeModuleConfig):
    executable: str = "./build/my_module"
    log_format: LogFormat = LogFormat.TEXT
```

With `LogFormat.JSON`, the module uses `message` as the log text. In this example, `device` and `baud` become structured fields:

```json
{"message": "sensor initialized", "device": "/dev/ttyUSB0", "baud": 115200}
```

Malformed lines fall back to plain text logging.

## Writing the C++ side

The header-only C++ SDK lives at [native/cpp/](/native/cpp/). Set `stdin_config: bool = True` in the Python config. Topics, config, and the transport's `session` and `qos` blocks then arrive as one JSON line on stdin instead of CLI args. A module includes `dimos/native.hpp`, subclasses `Module`, and calls `run_with_transport<M>()` from `main()`:

```cpp
#include "dimos/native.hpp"
#include "geometry_msgs/Twist.hpp"

using dimos::native::Builder;
using dimos::native::Config;
using dimos::native::Module;
using dimos::native::Output;
using geometry_msgs::Twist;

struct PongConfig {
    std::int64_t sample_config;
};

class Pong : public Module {
public:
    void build(Builder& builder, Config& config) override {
        config_ = config.parse<PongConfig>();
        confirm_ = builder.output<Twist>("confirm");
        builder.input<Twist>("data", &Pong::on_data, this);
    }

private:
    void on_data(const Twist& msg) {
        Twist reply = msg;
        reply.angular.z = static_cast<double>(config_.sample_config);
        confirm_.publish(reply);
    }

    Output<Twist> confirm_;
    PongConfig config_;
};

int main() {
    dimos::native::run_with_transport<Pong>();
    return 0;
}
```

The config is a plain aggregate struct. `config.parse<PongConfig>()` reflects over its fields (via PFR, C++20), so the struct declaration is the whole contract: every field is required, unknown fields are rejected, and there is no limit on field count. Python owns all defaults and always sends every field. Add a `void validate() const` method for range checks. It runs automatically after parsing. Input handlers run serialized on the dispatch thread. Each output publishes through its own worker, so a slow channel only stalls itself. A source-style module with no inputs (a sensor driver) overrides `handle()` with its own loop and `setup()`/`teardown()` for device lifecycle. Like a Rust module, it serves the module's own `start` and `stop`: `setup()` runs at launch, `start` runs `handle()`, and `stop` ends it, so `stop` returns once `teardown()` has run. A C++ module serves no other rpcs.

`run_with_transport` reads `DIMOS_TRANSPORT`, which the coordinator sets from the global `transport` setting, and opens LCM or zenoh. The zenoh side is built on [zenoh-c](https://github.com/eclipse-zenoh/zenoh-c) and [zenoh-cpp](https://github.com/eclipse-zenoh/zenoh-cpp), reads the same `session` and `qos` blocks the Rust SDK reads, and waits for the dialed endpoints to link before the module starts, so a C++ module behaves like a Rust one on either transport.

## RPCs served by a Rust module

A Rust module can serve its own RPCs. Callers use them like any `@rpc`. The Python wrapper declares each one as a typed stub with `@native_rpc`, which is the RPC's signature for callers and skills. The wrapper does not serve the stub. The process does, at the same address, over LCM or zenoh. Calling the stub from Python forwards the call to the process.

```python skip
class GainDemoConfig(NativeModuleConfig):
    executable: str = "result/bin/gain_demo"
    stdin_config: bool = True  # the rpc address reaches the process on stdin


class GainDemo(NativeModule):
    config: GainDemoConfig
    cmd: In[Twist]

    @native_rpc
    def set_gain(self, gain: float) -> bool: ...
```

On the Rust side, an `#[rpc]` field receives the calls, and every method of a `#[rpc_methods]` impl block is an RPC. Each call runs on the module's own loop, between messages, so it gets `&mut self` with no locks. Arguments arrive by position or by name and are deserialized with serde. A method returns `Result<T, E>`: `T` goes back to the caller, and an `Err` raises `RuntimeError` there. Bad arguments raise `TypeError`.

```rust
#[derive(Module)]
#[module(name = "gain_demo")]
struct GainDemo {
    #[input(decode = Twist::decode, handler = on_cmd)]
    cmd: Input<Twist>,
    #[rpc]
    rpc: RpcInbox,
    gain: f64,
}

#[dimos_module::rpc_methods]
impl GainDemo {
    async fn set_gain(&mut self, gain: f64) -> Result<bool, String> {
        self.gain = gain;
        Ok(true)
    }
}
```

At startup the process checks its methods against the wrapper's `@native_rpc` stubs.

### Start and stop

A Rust module always serves a start RPC, which the wrapper's `start` calls, and its module's `stop`. Methods named `start` and `stop` in the `#[rpc_methods]` block run when those are called:

```rust
#[dimos_module::rpc_methods]
impl GainDemo {
    async fn start(&mut self) -> Result<(), String> {
        self.device.open().map_err(|e| e.to_string())
    }

    async fn stop(&mut self) -> Result<(), String> {
        self.device.close().map_err(|e| e.to_string())
    }
}
```

`build()` listens on `core/register` (`dimos/core/register` on zenoh), launches the process with that channel and the kind and name to register as, and waits until the process registers there. Every registration shares that channel, so it says what it registers: `{kind: "module", name: <instance name>, rpcs: [...]}`, the RPCs the process serves, and `build()` raises if they differ from the `@native_rpc` stubs. The coordinator's `start` call then reaches the process through the wrapper and runs the Rust `start`. It returns once that finishes, and raises its error. Input handlers and RPCs only run after it. `stop()` runs the Rust `stop`, and the process then exits on its own. It gets SIGTERM only if it hangs. Without a wrapper, `start` runs right after setup and `stop` runs on SIGTERM.

A runnable example is [rpc_counter.rs](/packages/dimos-core/crates/dimos-module/examples/rpc_counter.rs).

## RPCs served by a Python module

A native process can also be Python, for code that needs its own interpreter or environment (Habitat runs python 3.9 from conda). It subclasses `NativeProcess` from [process.py](/packages/dimos-core/python/dimos/native_python/process.py), which needs only zenoh and cbor2, not dimos. Its `@rpc` methods are written like any module's, and `start` and `stop` are its hooks:

```python skip
from dimos.native_python.process import NativeProcess, rpc


class GainDemoProcess(NativeProcess):
    gain = 1.0

    def start(self) -> None:
        self.device = open_device(self.config["port"])

    def stop(self) -> None:
        self.device.close()

    @rpc
    def set_gain(self, gain: float) -> bool:
        self.gain = gain
        return True


if __name__ == "__main__":
    GainDemoProcess.main()
```

The wrapper names the class as its `process_class` and gets a forwarding RPC for each `@rpc` method, so it never writes `@native_rpc` stubs:

```python skip
class GainDemo(NativeModule):
    config: GainDemoConfig  # stdin_config = True
    process_class = GainDemoProcess
```

Calls run one at a time on the process's main thread, RPCs only after `start`. Work that keeps running between calls goes on a thread that `start` makes and `stop` ends. It is zenoh only, and values come back as plain CBOR, so a tuple arrives as a list.

## Examples

### Livox Mid-360 Module

The Livox Mid-360 LiDAR driver is a complete example at [`dimos/hardware/sensors/lidar/livox/module.py`](/packages/dimos-hardware/python/dimos/hardware/sensors/lidar/livox/module.py), wrapping a Rust binary:

```python skip
from dimos.core.stream import Out
from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.spec import perception

class Mid360Config(NativeModuleConfig):
    source_dir: str | None = "packages/dimos-hardware/crates/dimos-livox"
    executable: str = "result/bin/mid360_native"
    build_command: str | None = "nix build -L -f ../../../../native/rust dimos-livox"
    stdin_config: bool = True
    host_ip: str | None = None  # auto-detected on the lidar's subnet
    lidar_ip: str | None = None  # required for a live sensor
    frequency: float = 10.0
    enable_imu: bool = True
    frame_id: str = "lidar_link"
    # ... pcap replay and SDK port configuration

class Mid360(NativeModule, perception.Lidar, perception.IMU):
    config: Mid360Config
    lidar: Out[PointCloud2]
    imu: Out[Imu]
```

Usage:

```python skip
from dimos.hardware.sensors.lidar.livox.module import Mid360

autoconnect(
    Mid360.blueprint(host_ip="192.168.1.5"),
    SomeConsumer.blueprint(),
)
```

## Native sources in pip installations

An editable checkout builds from its own sources. A wheel has no native sources,
so an installed dimOS clones the repository the first time it builds a module. It
clones the tag of its release, such as `v0.1.0`, into a folder named after its
version, such as `repo-0.1.0`. The folder is in `site-packages/dimos/data/` of
the virtual environment. Without one it is in `~/.local/share/dimos/` (Linux) or
`~/Library/Application Support/dimos/` (macOS). An upgrade makes a new clone and
leaves the old one alone. A clone is never updated.

A version that has no release tag (a development build) uses one shared clone of
`main` in `repo-main`, and logs a warning because `main` may not match the
installed code. It looks for its tag again on every start, and clones the tag once
it exists. Without network access it keeps using the clone of `main`. Git and
network access are needed for the first build. The clone skips LFS files. Datasets
do not come from the clone. They are
[downloaded](/docs/development/large_file_management.md) on first use.

0.0.16 and older releases clone `main` instead of their tag. `main` no longer has
their datasets, and its native sources may not match them. Run them from a
checkout of their tag.

Source builds declare `source_dir` relative to the repository root and an
`executable` relative to that directory. Configuration rejects absolute source
paths, absolute build executables, and artifact paths that
escape the checkout. Cargo workspace outputs can use `../` within the checkout.
These paths do not depend on the Python file or a subclass's location.

For an externally provisioned binary, set `source_dir=None`,
`build_command=None`, and `executable="/path/to/binary"`. The process runs from
its executable directory. Relative executable paths are anchored to the caller's
current directory when the module is created; executable names are not searched
on PATH. No checkout is fetched in this mode.

The `cwd` config field was removed. Use `source_dir` for source builds. For an
external binary, pass absolute resource paths or use a launcher script if the
program needs a different working directory. Passing `cwd` raises a migration error.
Data downloads and IsolatedPython behavior are unchanged.

Nix-based modules still require Nix and their normal build dependencies. This
change does not establish additional platform or hardware support.

## Prebuilt binaries in an installation

An installation can ship its native modules already built. Set `DIMOS_NATIVE_DIR`
to the folder that holds them. dimOS can start those binaries without a source
checkout, Nix or a compiler.

```sh skip
DIMOS_NATIVE_DIR=/opt/dimos/native dimos --simulation run go2-sim-nav
```

The Go2 simulation also loads its robot model, walking policy and lidar occlusion
map from the `go2_sim` dataset. It is downloaded from the
data bucket on first use, also when all four native executables are prebuilt. Set
[`DIMOS_DATA_DIR`](/docs/development/large_file_management.md#a-data-directory-without-a-repository)
as well to read them from a directory that the installation ships.

Each module has a folder named after its executable, with the binary in `bin/`.
Libraries that the binary brings along go next to it, for example in `lib/`.

```
/opt/dimos/native/
    local_planner/
        bin/local_planner
        lib/
    dim_slam/
        bin/dim_slam
        lib/
```

With the setting:

- A module with a `source_dir` runs `$DIMOS_NATIVE_DIR/{name}/bin/{name}`. `{name}`
  is the file name of its `executable`. The process runs from that `bin/` folder.
- Nothing is built. `build_command`, `auto_build` and `--build-native` have no effect.
- A missing binary raises `FileNotFoundError` when the blueprint is built. The
  message names the module and the path.
- The folder holds one build of each module. Modules that choose a build by
  machine (dim_slam, depth2depth_cloud, the V4L2 camera) run the one that is there.
- An external binary (`source_dir=None`) is used as given.

## Auto Building

Creating a config or module does not fetch native sources. `build()` resolves the
source directory and prepares the executable. `start()` reuses that preparation,
or prepares it first when called directly. Recorder replay skips both native
preparation and launch.

If the executable is missing and `build_command` is set, preparation runs the
build command. With `build_command=None`, a missing executable is an error.
Build output is streamed line by line through structlog at `info`, with stderr merged into
stdout. `nix build` prints no build logs unless `-L` is passed, so the built-in modules all
include it.

```python skip
class MyLidarConfig(NativeModuleConfig):
    source_dir: str | None = "dimos/my_module/cpp"
    executable: str = "result/bin/my_lidar"
    build_command: str | None = "nix build -L .#my_lidar"
```

The resolved `source_dir` is used for both the build command and the runtime subprocess.

If the executable exists, preparation skips compilation unless `auto_build=True`
or `--build-native` requests a rebuild. `auto_build=False` does not disable
building a missing executable. Calling `build()` again checks these rules again.

### Rust modules

Every Rust crate in the repository is a member of one cargo workspace: the root
`Cargo.toml` lists the members and the version of each dependency two or more
of them share, and the root `Cargo.lock` is the only lock. One nix file,
[`native/rust/default.nix`](/native/rust/default.nix), builds any member, and a module's
`build_command` names that file relative to its `source_dir`:

```sh skip
cd packages/dimos-hardware/crates/dimos-livox
nix build -L -f ../../../../native/rust dimos-livox          # result/bin/mid360_native
nix build -L -f ../../../../native/rust lint.dimos-livox     # clippy
nix build -L -f ../../../../native/rust tests.dimos-livox    # its tests, run
```

A crate that depends on `dimos-module` builds against the checkout's copy, so a change to the
SDK or to a `.lcm` file needs no other edit. What only one crate needs from nix (system
libraries, features, hardware variants) goes in a `crate.nix` beside its `Cargo.toml`. The
header of `native/rust/default.nix` lists what that file may hold. To add a module, add its
folder to `members` in the root `Cargo.toml`.

### Faster builds via the Cachix substituter

Nix-built native modules can be substituted from the `dimensionalos` Cachix
cache (the same substituter CI uses) instead of compiled from source. Opt in
locally to skip cold compiles when the cache has them:

```
# ~/.config/nix/nix.conf  (single-user)  or  /etc/nix/nix.conf  (multi-user)
extra-substituters = https://dimensionalos.cachix.org
extra-trusted-public-keys = dimensionalos.cachix.org-1:20ynj6TjpoD3qTxkdNoeHtgs2G2pNvgAq1EQYLTHJXI=
```

The cache holds the native modules that ship in the `dimos` package, the ones
`bin/native-modules --build` builds. CI does not publish the examples under
[/examples/native-modules/](/examples/native-modules/), so their first run compiles them.
