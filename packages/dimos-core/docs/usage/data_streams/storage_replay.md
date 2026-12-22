# Sensor Storage and Replay

Record sensor streams to disk and replay them with original timing. Useful for testing, debugging, and creating reproducible datasets.

`TimedSensorStorage` writes pickle files, which `LegacyPickleStore` reads back (they are the same class). This is the legacy format, and `TimedSensorReplay` cannot read it. `TimedSensorReplay` reads one stream of a dataset in the memory store (`data/<dataset>.db`). To record into the memory store, run a blueprint with `--record`; see [Recording](/packages/dimos-core/docs/usage/recording.md).

## Quick Start

[Record and replay three readings in Python](#record-and-replay-a-sqlite-stream-in-python)
without a robot or a downloaded dataset. The **Recording** and **Replaying**
examples below use legacy pickle files and require your own data and callback.

### Recording

```python skip
from dimos.utils.testing.replay import TimedSensorStorage

# Create storage (directory in data folder)
storage = TimedSensorStorage("my_recording")

# Save frames from a stream (each frame needs a .ts timestamp)
storage.consume_stream(camera_stream)

# Or save manually
storage.save(frame1, frame2, frame3)
```

### Replaying

```python skip
from dimos.utils.testing.legacy_pickle import LegacyPickleStore
from reactivex import operators as ops

# Load recording
replay = LegacyPickleStore("my_recording")

# Iterate at original speed
for frame in replay.iterate_realtime():
    process(frame)

# Or as an Observable stream, waiting until playback finishes
replay.stream(speed=1.0).pipe(ops.do_action(process)).run()
```

## TimedSensorStorage

Stores sensor data with timestamps as pickle files. Each frame is saved as `000.pickle`, `001.pickle`, etc.

```python skip
from dimos.utils.testing.replay import TimedSensorStorage

storage = TimedSensorStorage("lidar_capture")

# Save individual frames (each uses its .ts)
storage.save(lidar_msg)

# Save multiple frames
storage.save(frame1, frame2, frame3)

# Subscribe to a stream
storage.consume_stream(lidar_stream)

# Or pipe through (emits each frame after saving it)
lidar_stream.pipe(storage.pipe_save).subscribe()
```

**Storage location:** Files are saved to the data directory under the given name (or to an absolute path). If the directory already contains pickle files, numbering continues after the last one.

**What gets stored:** Each frame as is. The `autocast` parameter transforms frames when they are read back:

```python skip
from dimos.robot.unitree.type.odometry import Odometry

# Convert raw recorded messages to typed ones on read
replay = LegacyPickleStore(
    "bee487130eb662bca73c7d84f14eaea0/unitree_office_walk/odom",
    autocast=Odometry.from_msg,
)
```

## TimedSensorReplay

Replays one stream of a dataset in the memory store with timestamp-aware iteration and seeking. Name it `"<dataset>/<stream>"`; the dataset is a reference without its `.db`, downloaded on first use like other data.

### Basic Iteration

```python skip
from dimos.utils.testing.replay import TimedSensorReplay

replay = TimedSensorReplay("e66f5472e72f370446d8dcd802f70f3c/go2_bigoffice/lidar")

# Iterate all frames (ignores timing)
for frame in replay.iterate():
    process(frame)

# Iterate with timestamps
for ts, frame in replay.iterate_ts():
    print(f"Frame at {ts}: {frame}")

# Iterate with relative timestamps (from start)
start = replay.first_timestamp()
for ts, frame in replay.iterate_ts():
    print(f"At {ts - start:.2f}s: {frame}")
```

### Realtime Playback

`stream()` returns an observable that emits each frame at its recorded time. `.run()` blocks until the last frame, so each playback below finishes before the next one starts:

```python skip
from reactivex import operators as ops

# Play at original speed, blocking until playback finishes
replay.stream().pipe(ops.do_action(process)).run()

# Then play at 2x speed
replay.stream(speed=2.0).pipe(ops.do_action(process)).run()

# Then play at half speed
replay.stream(speed=0.5).pipe(ops.do_action(process)).run()
```

`.run()` raises `SequenceContainsNoElementsError` if the replay has no frames, and never returns with `stream(loop=True)`. For background playback, see [Observable Stream](#observable-stream) below.

`LegacyPickleStore` also has `iterate_realtime(speed=...)`, which blocks between frames.

### Seeking and Slicing

```python skip
# Start 10 seconds into the recording
for ts, frame in replay.iterate_ts(seek=10.0):
    process(frame)

# Play only 5 seconds starting at 10s
for ts, frame in replay.iterate_ts(seek=10.0, duration=5.0):
    process(frame)

# Loop forever
for ts, frame in replay.iterate_ts(loop=True):
    process(frame)
```

### Finding Specific Frames

Apply a recording window to a finite stream before looking up a frame. For example,
`window.apply(stream).closest(ts, tolerance)` returns the nearest matching observation
inside that window. A tie selects the earlier timestamp. An empty match raises
`LookupError`. The legacy adapter below searches the whole stream and returns
`None` when there is no match.

```python skip
# Nearest frame within 1s of an absolute timestamp (None if there is none)
timestamp = replay.first_timestamp() + 5.0
frame = replay.find_closest(timestamp)

# Find the first frame at or after 30s from the start
frame = replay.find_closest_seek(30.0)

# With tolerance (returns None if no match within 0.1s)
frame = replay.find_closest(timestamp, tolerance=0.1)
```

### Observable Stream

The `.stream()` method returns an Observable that emits frames with original timing.
`subscribe()` delivers the first frame before returning; subsequent frames arrive
on timer threads. Keep the program alive while listening, and dispose the
subscription when finished. For finite playback in a script, use the blocking
form shown above.

```python skip
# Stream at 2x with seeking
subscription = replay.stream(
    speed=2.0,
    seek=10.0,      # Start 10s in
    duration=30.0,  # Play for 30s
    loop=True       # Loop forever
).subscribe(process)

try:
    input("Press Enter to stop playback\n")
finally:
    subscription.dispose()
```

## Usage: Replay Instead of Hardware

[`Go2Replay`](/packages/dimos-unitree/python/dimos/robot/unitree/go2/replay.py) stands in for the robot by playing a recorded dataset from the memory store. With replay on, `GO2Connection.blueprint()` gives a `Go2Replay` instead, which runs the full perception pipeline against recorded data:

```bash skip
dimos --replay run unitree-go2
```

Replay your own recording with
`dimos --replay --replay-db recordings/<run-id>/memory.db run unitree-go2`.

## Record and replay a SQLite stream in Python

Run this example in the environment created by the
[dimOS installer](/docs/installation/index.md). Python's `sqlite3` module must
use SQLite 3.45 or later and support loading the `sqlite-vec` extension.

Store three simulated temperatures with timestamps a quarter second apart.
Close the temporary database, then reopen it to play the readings back.

```python no-result
from pathlib import Path
from tempfile import TemporaryDirectory

from reactivex import operators as ops

from dimos.memory.store.sqlite import SqliteStore
from dimos.utils.testing.replay import timed_playback

with TemporaryDirectory() as folder:
    path = Path(folder) / "readings.db"
    with SqliteStore(path=path) as writer:
        temperatures = writer.stream("temperature", int)
        temperatures.append(20, ts=10.0)
        temperatures.append(21, ts=10.25)
        temperatures.append(19, ts=10.5)

    with SqliteStore(path=path) as reader:
        def readings():
            for obs in reader.stream("temperature", int).order_by("ts"):
                yield obs.ts, obs

        replay = timed_playback(readings)
        replay.pipe(ops.do_action(lambda obs: print(obs.ts, obs.data))).run()
```

Expect `10.0 20`, `10.25 21` and `10.5 19` on separate lines (seconds and °C).
Iteration alone reads the samples without pausing. `timed_playback` uses the
timestamps to schedule each reading. `.run()` waits for playback to finish
before the store closes.

## Data Format

Each pickle file of a `TimedSensorStorage` recording contains a tuple `(timestamp, data)`:

- **timestamp**: The frame's `.ts`, a Unix timestamp (float)
- **data**: The sensor data

Files are numbered sequentially: `000.pickle`, `001.pickle`, etc.

Recordings are stored in the `data/` directory. See [Data Loading](/docs/development/large_file_management.md) for how data storage works, including how large datasets are downloaded.

## API Reference

### TimedSensorStorage

| Method                       | Description                                       |
|------------------------------|---------------------------------------------------|
| `save(*frames)`              | Save one or more frames, using each frame's `.ts` |
| `pipe_save(observable)`      | Operator for `.pipe()`: saves and re-emits frames |
| `consume_stream(observable)` | Subscribe and save; returns the subscription      |

### LegacyPickleStore (`TimedSensorStorage` is the same class)

| Method                                                      | Description                                    |
|-------------------------------------------------------------|------------------------------------------------|
| `iterate(seek, duration, from_timestamp, loop)`                | Iterate frames (no timing)                     |
| `iterate_ts(seek, duration, from_timestamp, loop)`             | Iterate `(timestamp, frame)`                   |
| `iterate_realtime(speed, seek, duration, from_timestamp, loop)` | Iterate, sleeping to match the original timing |
| `stream(speed, seek, duration, from_timestamp, loop)`          | Observable with original timing                |
| `find_closest(timestamp, tolerance=None)`                     | Nearest frame to an absolute timestamp          |
| `find_closest_seek(relative_seconds, tolerance=None)`         | Nearest frame to a time from the start          |
| `first()`, `first_timestamp()`                                | First frame, first timestamp                    |
| `load_one(index)`                                            | `(timestamp, frame)` of one pickle file         |
| `len(store)`                                                 | Number of frames                               |

### TimedSensorReplay

| Method                                                | Description                       |
|-------------------------------------------------------|-----------------------------------|
| `iterate()`                                           | Iterate frames (no timing)        |
| `iterate_ts(seek, duration, from_timestamp, loop)`    | Iterate with absolute timestamps  |
| `stream(speed, seek, duration, from_timestamp, loop)` | Observable with original timing   |
| `find_closest(timestamp, tolerance=1.0)`              | Nearest frame to an absolute timestamp |
| `find_closest_seek(seconds)`                          | Find frame by relative time       |
| `first()`                                             | Get first frame                   |
| `first_timestamp()`                                   | Get first timestamp               |
| `count()`                                             | Number of frames                  |
| `load_one(index)`                                     | `(timestamp, frame)` at an index  |
