# Recording

`--record` writes the selected streams from a blueprint to one recording artifact.
The stable default remains the Python SQLite recorder. `--record mcap` records
with the Rust engine, which is experimental while it is evaluated.

```bash
dimos --record --simulation run unitree-go2
dimos --record --robot-ip 192.168.123.161 run unitree-go2
```

Bare `--record` means `--record sqlite`. SQLite writes `<run-id>/memory.db`
and MCAP writes `<run-id>/memory.mcap` under the recording root, the first of:

1. `recordingsDir` in `DIMOS_APP`, the JSON Desktop starts its apps and the
   gateway with. Desktop sets it only when you choose a folder in its settings.
2. `DIMOS_RECORDINGS_DIR`, if you export it yourself.
3. `recordings.dir` in Desktop's `config.yaml` (in `DIMOS_APP`'s `home`, else
   `~/.dimos`), read as the gateway reads it.
4. The checkout's `recordings/` directory or, with default XDG settings,
   `~/.local/state/dimos/recordings/` for an installed package.

A run the Desktop Launcher starts inherits the gateway's environment, so it
records into the folder the gateway's `GET /history/recordings` names, which is
the one the Recordings app shows.

A relative folder from 1 or 3 is under the checkout. A `DIMOS_APP` that isn't
JSON, or a `config.yaml` that is missing, unreadable or has no `recordings.dir`,
is passed over.

`<run-id>` is the same `YYYYMMDD-HHMMSS-<4 hex>-<blueprint>` used by the run's
`logs/` directory.

## Experimental Rust engine

The format selects the engine. `--record mcap` records with the native engine:

```bash
dimos --record mcap run unitree-go2
```

Python remains the default because the native recorder is experimental. The
Python engine writes only SQLite and the Rust engine writes only MCAP.

The Rust engine is one process, `dimos-transport-recorder`, which `dimos run`
starts before it deploys any module. It records every message published under
the run's zenoh key prefix exactly as it was published. Nothing is decoded or
re-encoded, so a raw image is stored as it was sent and compressed only by the
file's zstd. It needs the zenoh transport, and any other transport is rejected
before startup. In a hosted run it runs once, on the machine that launched the
run.

The engine automatically prepares `dimos-transport-recorder` through the shared
[native source workflow](/packages/dimos-core/docs/usage/native_modules.md#native-sources-in-pip-installations).
This works from pip installations and editable checkouts. A cache miss builds
from source, in the checkout or in the clone that an installed dimOS makes.
With `DIMOS_NATIVE_DIR` set, the engine runs the
[prebuilt recorder](/packages/dimos-core/docs/usage/native_modules.md#prebuilt-binaries-in-an-installation) and builds nothing.

After preparation, startup waits until the recorder says it is subscribed, which
is once its zenoh session links. A preparation, configuration, or subscription failure stops startup. If it exits
unexpectedly after startup, the error is logged and the rest of `dimos run`
continues. There is no automatic fallback to Python.

The recorder finishes its own file:

- When the run stops, `dimos run` and `dimos stop` wait for the recorder to
  write what it holds and the file's index. The wait has no time limit, because
  a long recording takes a while to index.
- `dimos stop --force` kills the recorder and leaves the file unfinished.
- If the run's process is killed, the recorder notices and finishes the file.
- `dimos status` lists the recorder as `recording`, `finishing`, `finished` or `dead`
  (exited without finishing its file).

It holds at most 512 MiB of messages between zenoh and the file. Past that it
drops messages and counts the drops per stream, so it never slows the run. Its
log is `logs/<run-id>/recorder-memory.log`, with a warning when it drops and a
health line every minute (memory, messages written and dropped per stream, lag
and file size). These limits and periods are fields of `RecorderConfig` in
`packages/dimos-core/python/dimos/experimental/memory/rust_cli_recorder.py`.

### Recording a running instance

The same recorder can attach to an instance that is already running, and detach
again, without touching the instance:

```bash
dimos record start
dimos record start --topics lidar,odom,tf
dimos record stop
```

- `dimos record start` writes a new file each time, `recordings/<run-id>/memory-<HHMMSS>.mcap`,
  so it never collides with `memory.mcap` or an earlier start. A second start in the same
  second gets `memory-<HHMMSS>-2.mcap`. The log has the file's name:
  `logs/<run-id>/recorder-memory-<HHMMSS>.log`.
- `dimos record stop` finishes every recording of the instance, including one
  started by `dimos run --record mcap`, and waits for the files.
- Both take `--run <run-id>`. The default is the running instance of the active
  domain, the one `dimos status` shows.
- `--topics` is not checked against the blueprint. A glob that matches no stream
  records nothing.
- A recorder that attaches late misses messages published only once before it
  attached, because publishers keep no history. Streams that repeat are recorded
  from the moment it attaches.
- The instance must be on the zenoh transport. It does not need to have been
  started with `--record mcap`.

A recorder started either way is stopped the same way: by `dimos record stop`,
by `dimos stop`, or by the instance's process ending.

## Choosing streams

`--record-topics` takes comma-separated globs on the stream name (the blueprint name, e.g. `lidar`, not `/lidar`). Default `*`.

```bash
dimos --record --record-topics color_image run unitree-go2
dimos --record --record-topics lidar,odom,tf run unitree-go2
dimos --record --record-topics 'global_*' run unitree-go2
```

A pattern that matches no stream throws an error at startup, listing the valid stream names of the given blueprint.

The Rust engine names a stream by the topic it is on, with `/` written as `_`.
That is the blueprint name unless the blueprint pins the stream to another
topic: one pinned to `/go2/odom` is `go2_odom`, both in `--record-topics` and
in the file.

With the Python engine, streams whose type is not a dimOS message (`Any`,
`dict`) are not recorded, and startup fails if none of the selected streams is
recordable. The Rust engine records every selected stream. One whose type is
not a dimOS message reads back as bytes.

## Inspecting and replaying

`dimos mem summary` and `dimos mem rerun` accept a `.db` or `.mcap` path, a
[data reference](/docs/development/large_file_management.md), a dataset name in cwd/project/data, or a recording folder name
such as `20260830-120000-1a2b-unitree-go2`. They also find cloud downloads by their
stored filename or stem, original filename or stem, timestamp-and-ID tag, or
upload ID prefix. Downloads store only the first eight ID characters; use that
stored ID or a shorter unique prefix, not the full upload ID.

Lookup checks cwd and the checkout (`~/.local/state/dimos/` for an installed
package), then the data directory, before searching the default recording and download
directories. If recording or download aliases
match multiple files, the error lists every candidate; use an explicit path to
choose one. Recordings or downloads saved under a custom root require a path.

Export five seconds of a SQLite recording without opening the viewer or
publishing to the bus.

```bash
dimos mem rerun memory.db --seek 30 --seconds 5 --no-gui --out incident.rrd
```

`--seek` counts from the earliest observation across all streams in a `.db`.
The clip includes 30 seconds and excludes 35 seconds. Its timeline starts at
the requested cut, so a missing or unencodable image leaves a gap. Omit `--seconds`
to export the rest. The clip carries forward the last known transforms and
matching camera intrinsics. For each raw or compressed image stream, the
first valid image determines the frame ID and pixel dimensions to match.
The clip skips missing or undecodable calibration rows and uses the latest
matching calibration at or before the cut. If the first match comes later
in the clip, calibration starts then. It also waits for the camera's own
transform. Compressed video may start at the next keyframe.

With `--seek` (including `--seek 0`), `--seconds` must be positive. Without
`--seek`, both `.db` and `.mcap` keep the full recording by default and
`--seconds` includes the endpoint measured from the first renderable arrivals.
Choose a regular output file separate from the recording and its payloads.
Output symlinks are refused. Replacing an export requires the same file owner
and keeps only the owner's existing read and write permissions. An empty TF
bundle can set the time origin for a full export. If the selected interval
contains no drawable data, the existing export stays intact.

View contents of the memory by stream:
```console
$ dimos mem summary recordings/<run-id>/memory.db

┏━━━━━━━━━━━━━━━━━┳━━━━━━━━━━━━━━━━━━━━━━━━━━━┳━━━━━━━┳━━━━━━━┳━━━━━━┳━━━━━━━━━━━━━━━━━━━━━┳━━━━━━━━━━┳━━━━━━━━━━━━┓
┃ Stream          ┃ Type                      ┃ Items ┃ Poses ┃   Hz ┃ Start (UTC)         ┃ Duration ┃       Size ┃
┡━━━━━━━━━━━━━━━━━╇━━━━━━━━━━━━━━━━━━━━━━━━━━━╇━━━━━━━╇━━━━━━━╇━━━━━━╇━━━━━━━━━━━━━━━━━━━━━╇━━━━━━━━━━╇━━━━━━━━━━━━┩
│ lidar           │ sensor_msgs.PointCloud2   │   146 │     - │  1.9 │ 2026-10-22 15:28:34 │    75.9s │  15.10 MiB │
│ color_image     │ sensor_msgs.Image         │ 1,356 │     - │ 18.5 │ 2026-10-22 15:28:36 │    73.4s │  14.93 MiB │
│ global_map      │ sensor_msgs.PointCloud2   │    29 │     - │  0.4 │ 2026-10-22 15:28:39 │    70.4s │   3.54 MiB │
│ tf              │ tf2_msgs.TFMessage        │ 3,583 │     - │ 48.8 │ 2026-10-22 15:28:36 │    73.4s │   1.04 MiB │
│ global_costmap  │ nav_msgs.OccupancyGrid    │    29 │     - │  0.4 │ 2026-10-22 15:28:39 │    70.4s │ 750.88 KiB │
│ odom            │ geometry_msgs.PoseStamped │ 3,583 │     - │ 48.8 │ 2026-10-22 15:28:36 │    73.4s │ 300.92 KiB │
│ camera_info     │ sensor_msgs.CameraInfo    │    76 │     - │  1.0 │ 2026-10-22 15:28:37 │    75.0s │  27.46 KiB │
│ mapper_frame_ms │ std_msgs.Float32          │   146 │     - │  2.0 │ 2026-10-22 15:28:37 │    72.6s │   1.71 KiB │
│ pgo_keyframes   │ geometry_msgs.PoseArray   │     1 │     - │    - │ 2026-10-22 15:28:34 │     0.0s │    90.00 B │
│ goal_request    │ geometry_msgs.PoseStamped │     1 │     - │    - │ 2026-10-22 15:29:50 │     0.0s │    86.00 B │
│ nav_cmd_vel     │ geometry_msgs.Twist       │     1 │     - │    - │ 2026-10-22 15:29:50 │     0.0s │    56.00 B │
│ pgo_loops       │ nav_msgs.LineSegments3D   │     1 │     - │    - │ 2026-10-22 15:28:34 │     0.0s │    34.00 B │
├─────────────────┼───────────────────────────┼───────┼───────┼──────┼─────────────────────┼──────────┼────────────┤
│ total           │                           │ 8,952 │       │      │                     │          │  35.66 MiB │
└─────────────────┴───────────────────────────┴───────┴───────┴──────┴─────────────────────┴──────────┴────────────┘
```

To replay a dimOS recording without the original robot stack, use the `replay` blueprint.
For a view-only export that does not publish to the bus, use `dimos mem rerun` with
the recording path and `--no-gui` instead.

**Replay republishes recorded streams, including commands.** Use an offline computer
with no robot attached or other stacks running. Choose an unused [Zenoh domain](/packages/dimos-core/docs/usage/transports/index.md)
and replace the example run ID below with yours.

```bash
recording=recordings/20260830-120000-1a2b-unitree-go2/memory.db
dimos --transport=zenoh --zenoh-domain replay-check --replay-db "$recording" --viewer none run replay
```

Stop with Ctrl+C. To see the streams in Rerun, first review [network exposure](/packages/dimos-visualization/docs/usage/visualization.md#network-exposure),
then omit `--viewer none`. Keep the run directory in the path so Rerun can recover the original blueprint's layout when available.

To feed recorded inputs into the Go2 navigation stack instead, use `--replay` with `unitree-go2`:

```bash
dimos --replay --replay-db recordings/<run-id>/memory.db run unitree-go2
dimos --replay --replay-db recordings/<run-id>/memory.mcap run unitree-go2
```

An MCAP replay loads each replayed stream into memory at start, so memory use grows with the length of the recording.

A recorder that is killed before it closes the file leaves an MCAP without an index, which dimOS cannot open. Rebuild the index with the [mcap CLI](https://mcap.dev/guides/cli), which is installed separately, then use the recovered file:
```bash
mcap recover recordings/<run-id>/memory.mcap -o recovered.mcap
```

`--replay` swaps the robot connection for the recording; it needs `lidar`, `odom`, and `color_image`, so record all streams (the default) if you intend to replay. Poses are not stored per frame; `tf` is recorded like any other stream and `dimos map global` uses it to register clouds.

To rename or drop streams in a SQLite recording, write a new copy:

```bash
dimos map rename recordings/<run-id>/memory.db --rename color_image=camera --out renamed.db
```

The copy keeps the original encoding and payload bytes, including JPEG color
images and lossless depth images. Rows with search embeddings retain their vectors
under the new stream name and observation IDs. Custom vector stores that serve as
copy sources must implement `VectorStore.get` to look up embeddings by observation ID.

## Spatial queries

`stream.near(pose, radius)` matches the pose attached to each observation. `--record` attaches none, so `near()` on a fresh recording returns nothing and warns. The `Poses` column of `dimos mem summary` counts the observations that have a pose.

When `near()` follows a transformation, it checks the transformed observations. If the transformed stream is nonempty and has no poses, it warns when that stream ends; a live stream may never end. A transformation that attaches poses can make spatial queries work without changing the recording.

`dimos map pose-fill` writes a copy of a SQLite recording with poses attached to one stream:

```bash
dimos map pose-fill recordings/<run-id>/memory.db --target color_image --pose-source odom
```

- `--target` is the stream that gets the poses (default `lidar`).
- `--pose-source` is a stream of pose messages, such as `PoseStamped` or `Odometry` (default `odom`). Each target observation takes the pose nearest in time.
- By default, the copy lands beside the source as `<source>_posed.db`. The printed `dimos mem summary` command shows pose counts for the copied streams. Run pose-fill on the copy to fill another stream.
- Target observations with no pose within `--tolerance` (default 0.1 s) are left out of the copy.
- MCAP recordings cannot be pose-filled. Record with `--record sqlite` for spatial queries.

## Behavior

- Off unless `--record`. The Python engine is never active under `--replay`.
  The Rust engine records a replay run like any other.
- The Python recorder automatically subscribes to new streams when modules are
  added to a recording run through `Dimos.connect().run(...)`. The same topic
  filters apply, and messages go into the run's existing `memory.db`.
- The Python recorder uses one writer thread. Its queue holds 1000 messages, then
  drops and warns. The Rust recorder writes on one thread and bounds what it
  holds by bytes, not by message count.
- We also still have explicit recorder modules (`unitree-go2-memory`, `unitree-go2-mid360-record`) that are unaffected and still record their own streams. These will be deprecated shortly.
