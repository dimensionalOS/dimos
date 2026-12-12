# Prepare and inspect a recording

Start with a complete dimOS recording directory containing `schema.json` and its
MCAP or SQLite payload. This workflow produces a local LeRobot dataset; it does
not require a running robot. Copy the whole recording directory if conversion
runs on another machine.

## Can I use this demonstration for training?

Check each saved episode before export. Run these commands on the
[two example collections](#make-two-example-collections) or substitute your
own collection directory. Passing just the database skips the schema checks.

```bash skip
dimos imitation inspect complete --json
dimos imitation inspect gap --json
```

Each collection has one saved episode at 30 Hz. The second lacks the fifth
overhead image. Both commands exit zero. Read `quality[0]` for this episode
(times rounded to two decimals).

| Collection | `emitted_frames` / `expected_frames` | `max_gaps_ms.overhead` | `valid` |
| --- | --- | --- | --- |
| `complete` | 9 / 9 | 33.33 | `true` |
| `gap` | 8 / 9 | 66.67 | `false` |

For `gap`, `rejection_reasons` reports an overhead rate of 26.25 Hz below the
28.50 Hz minimum and no aligned sample at 10.133333 s. Check that camera's
capture before collecting again. An episode left open appears separately in
`incomplete_episodes`. A missing or empty `quality` list means no assessment.

Only the first example passes the timing checks for [export](#inspect-and-convert).
Review task success separately.

## Inspect and convert

After stopping collection, inspect the recording and export its saved episodes:

```bash skip
dimos imitation inspect recordings/session-001
dimos imitation prepare recordings/session-001 --output datasets/session-001
dimos imitation inspect datasets/session-001
```

`inspect` prints a human-readable summary for either a recording or a prepared
dataset. Recordings show episode totals, stream message counts, and quality
metrics with units. Failed and incomplete episodes are always listed. Quality
checks describe the data, not whether the robot completed the physical task.

Use `--verbose` to see every assessed episode, or `--json` for the complete
machine-readable result with unrounded values:

```bash skip
dimos imitation inspect recordings/session-001 --verbose
dimos imitation inspect recordings/session-001 --json
```

Dataset summaries show frame counts, rates, episode lengths, feature shapes and
types, and statistics availability. Redirecting output keeps the readable
format; use `--json` explicitly for scripts. `--json` takes precedence over
`--verbose` when both are supplied.

Preparation requires a new output directory. Without `--output`, it writes to
`~/.local/state/dimos/datasets/<recording-directory-name>` by default.

Before training, view an episode in Rerun:

```bash skip
dimos imitation visualize datasets/session-001 --episode 0
```

The viewer shows camera images, joint states, and actions on a shared timeline.
Use its playback controls to play, pause, and scrub through the episode. Episode
indices start at zero; omitting `--episode` selects the first episode.

Visualization requires a local graphical display and a prepared LeRobot dataset,
not a raw recording. It runs LeRobot's existing viewer in the isolated Python
environment and streams loading progress to the terminal. Unlike inspection,
visualization decodes the episode's frames, so loading can take longer. Dataset
loading is local-only; missing files are not downloaded from Hugging Face.

## Resolve preparation failures

Use the reported episode and feature to locate the problem. Check that image
shapes and joint names match the saved schema and that required source samples
exist. Command streams need an initial target for every declared joint. Do not
substitute measured state for missing commands.

Use a new output path when the target directory already exists. For source
semantics, alignment defaults, and export keys, see
[Recordings and profiles](/docs/capabilities/manipulation/learning/reference/recordings-and-profiles.md).

Preparation imports recorded message types. Prepare trusted recordings and
install custom message packages in the conversion environment.

## Make two example collections

In an empty directory, run this in the dimOS developer environment (main
`389692364c`, Python 3.14). PyPI 0.0.16 also has the inspection command.
This generates synthetic frames and joint positions without a robot.

```python skip
from pathlib import Path
import numpy as np
from dimos.imitation.collection.episode import EpisodeStatus
from dimos.imitation.dataprep.schema import FeatureSpec, RecordingSchema, SyncConfig
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.String import String

views = {name: FeatureSpec(stream=name, field="data", dtype="video",
                           shape=(8, 8, 3), names=["height", "width", "channels"])
         for name in ("wrist", "overhead")}
joint = FeatureSpec(stream="measured", field="position", dtype="float32",
                    shape=(1,), names=["elbow"])
schema = RecordingSchema(payload="recording.db", observation={**views, "state": joint},
                         action={"action": joint},
                         sync=SyncConfig(anchor="wrist", rate_hz=30, tolerance_ms=20))

for folder in (Path("complete"), Path("gap")):
    folder.mkdir()
    (folder / "schema.json").write_text(schema.model_dump_json())
    with SqliteStore(path=str(folder / schema.payload)) as store:
        status = store.stream("status", String, codec="json")
        start = EpisodeStatus(ts=10, state="recording", last_event="start",
                              episodes_saved=0, episodes_discarded=0, task_label="bend")
        status.append(String(start.to_json()), ts=start.ts)
        for i in range(9):
            t = start.ts + i / 30
            pose = JointState(ts=t, name=["elbow"], position=[i / 10])
            store.stream("measured", JointState).append(pose, ts=t)
            image = Image(ts=t, format=ImageFormat.RGB, data=np.full((8, 8, 3), i, np.uint8))
            store.stream("wrist", Image).append(image, ts=t)
            if folder.name == "complete" or i != 4:
                store.stream("overhead", Image).append(image, ts=t)
        end = start.model_copy(update=dict(ts=t, state="idle", last_event="save", episodes_saved=1))
        status.append(String(end.to_json()), ts=t)
```
