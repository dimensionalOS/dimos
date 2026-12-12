# Sensor Storage and Replay

Record robot sensor data in SQLite and replay it in Python with the original timing.
For a running blueprint, see [Recording](/docs/usage/recording.md).

## Quick Start

With [dimOS installed](/docs/installation/index.md), try three simulated gyroscope readings without a robot, ROS or a dataset.
This records the angular velocity about the z axis in radians per second, then reopens the
database and plays the samples back 0.25 seconds apart.

```python
from pathlib import Path
from tempfile import TemporaryDirectory

from reactivex import operators as ops

from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.utils.testing.replay import timed_playback

with TemporaryDirectory() as directory:
    path = str(Path(directory) / "memory.db")
    with SqliteStore(path=path) as store:
        imu = store.stream("imu", Imu)
        for ts, rate in [(1.0, 0.0), (1.25, 0.5), (1.5, 0.0)]:
            imu.append(Imu(ts=ts, angular_velocity=Vector3(0, 0, rate)), ts=ts)

    with SqliteStore(path=path, must_exist=True) as store:
        samples = store.stream("imu", Imu)
        replay = timed_playback(lambda: ((row.ts, row.data) for row in samples))
        replay.pipe(ops.do_action(lambda msg: print(msg.ts, msg.angular_velocity.z))).run()
```

```results
1.0 0.0
1.25 0.5
1.5 0.0
```

`.run()` waits for the last sample before the store closes and the temporary directory is removed.
For an existing dimOS dataset, see [TimedSensorReplay](#timedsensorreplay).

## TimedSensorStorage

This legacy format stores sensor data with timestamps as pickle files. Read them with `LegacyPickleStore` (the same class). `TimedSensorReplay` cannot read them. Each frame is saved as `000.pickle`, `001.pickle`, etc.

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
from dimos.utils.testing.legacy_pickle import LegacyPickleStore

# Convert raw recorded messages to typed ones on read
replay = LegacyPickleStore(
    "unitree_office_walk/odom",
    autocast=Odometry.from_msg,
)
```

## TimedSensorReplay

Replays one stream of a dataset in the memory store with timestamp-aware iteration and seeking. Name it `"<dataset>/<stream>"`; the dataset is `data/<dataset>.db`, downloaded on first use like other data.

### Basic Iteration

```python skip
from dimos.utils.testing.replay import TimedSensorReplay

replay = TimedSensorReplay("go2_bigoffice/lidar")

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

```python skip
# First recorded frame within 1s of an absolute timestamp, not the nearest one
# (None if there is none). Use a small tolerance for a frame near the timestamp.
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

[`Go2Replay`](/dimos/robot/unitree/go2/replay.py) stands in for the robot by playing a recorded dataset from the memory store. With replay on, `GO2Connection.blueprint()` gives a `Go2Replay` instead, which runs the full perception pipeline against recorded data:

```bash skip
dimos --replay run unitree-go2
```

Replay your own recording with
`dimos --replay --replay-db recordings/<run-id>/memory.db run unitree-go2`.

## Data Format

Each pickle file of a `TimedSensorStorage` recording contains a tuple `(timestamp, data)`:

- **timestamp**: The frame's `.ts`, a Unix timestamp (float)
- **data**: The sensor data

Files are numbered sequentially: `000.pickle`, `001.pickle`, etc.

Recordings are stored in the `data/` directory. See [Data Loading](/docs/development/large_file_management.md) for how data storage works, including Git LFS handling for large datasets.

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
| `find_closest(timestamp, tolerance=1.0)`              | First frame within tolerance of an absolute timestamp |
| `find_closest_seek(seconds)`                          | Find frame by relative time       |
| `first()`                                             | Get first frame                   |
| `first_timestamp()`                                   | Get first timestamp               |
| `count()`                                             | Number of frames                  |
| `load_one(index)`                                     | `(timestamp, frame)` at an index  |
