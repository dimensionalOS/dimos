# Offline dataset preparation

DataPrep reads a completed DimOS SQLite (`.db`) or MCAP (`.mcap`) recording,
selects saved episodes, aligns the configured features, and writes a dataset.
Inspection and export use the same feature validation and alignment plan.
The source recording remains unchanged.

## Inspect and prepare a recording

The CLI uses the `schema.json` saved in each collection directory:

```bash
dimos imitation inspect /path/to/recording
dimos imitation prepare /path/to/recording --output /path/to/new-dataset
dimos imitation inspect /path/to/new-dataset
```

Replace these paths with your recording and a new output directory. Inspection
reports stream counts, episode status and quality using the saved schema.
Preparation exports a LeRobot dataset. See
[recordings and profiles](/packages/dimos-imitation/docs/capabilities/manipulation/learning/reference/recordings-and-profiles.md)
for the collection layout.

For a standalone `.db` or `.mcap` file, `dimos imitation inspect /path/to/session.db`
reports stream and episode counts. To assess quality or export HDF5, use the
Python API with a `DataPrepConfig`. Start from
[example_config.json](/packages/dimos-imitation/python/dimos/imitation/dataprep/example_config.json), adapt its
feature names and shapes, and set `source`, `output.format` and `output.path`.
The example's action uses measured `coordinator_joint_state` snapshots. Naming
it `joint_target` does not turn those measurements into commands.

For MCAP, sample alignment uses source/publish timestamps, rather than reception
timestamps. Recorded message-type metadata supplies codecs for supported typed
channels; the reader environment must contain their Python message classes.

## Explicit features

`observation` and `action` each map a distinct configured feature name to a
`FeatureSpec` in [schema.py](/packages/dimos-imitation/python/dimos/imitation/dataprep/schema.py). Each feature declares:

| Field | Meaning |
| --- | --- |
| `stream` | Recorded source stream name. |
| `field` | Optional message attribute or dictionary key, such as `position`. |
| `dtype` | NumPy dtype for numerical data, or `video` for uint8 image arrays. |
| `shape` | Exact per-frame dimensions, excluding the time axis. |
| `names` | Ordered vector element names, or image axis names. |
| `source_kind` | `snapshot` (default) or `joint_position_updates`. |
| `message_type` | Optional live-capture Python message class; omitted from JSON. |

The same `FeatureSpec` is used for live collection and offline preparation.
Offline configurations need no `message_type`: recorded channel metadata owns
decoding. Collection requires a message class for every captured stream and
checks its native codec before creating the recorder. Saved feature schemas and
the isolated-runtime JSON protocol contain only the portable projection fields.

Both source kinds use the same alignment planner. They describe different
recorded meanings, not separate observation/action pipelines: a measured
snapshot may align to a nearby future sample, while an commanded target must use
only prior commands and retain joints omitted by sparse updates. Both can use
`JointState` messages, so the message class cannot choose this meaning for you.

JointState vectors are projected by joint name into the configured order.
Missing joints, duplicate source joint names, shape mismatches and non-finite
numeric values are validation errors. Numerical features are converted to the
declared dtype. Video features must match their declared shape and contain
uint8 image data. Features sharing a recorded stream must agree on its
`source_kind`.

This executable example defines measured observations and commanded-target
actions separately. It only validates a config; building requires the named
recorded streams to exist.

```python no-result
from dimos.imitation.dataprep.schema import (
    RecordingSchema,
    DataPrepConfig,
    FeatureSpec,
    OutputConfig,
    SyncConfig,
)

joints = ["arm/joint1", "arm/gripper"]
config = DataPrepConfig(
    recording_schema=RecordingSchema(
        observation={
            "observation.state": FeatureSpec(
                stream="coordinator_joint_state",
                field="position",
                dtype="float32",
                shape=(2,),
                names=joints,
            ),
        },
        action={
            "action": FeatureSpec(
                stream="coordinator_joint_command",
                field="position",
                dtype="float32",
                shape=(2,),
                names=joints,
                source_kind="joint_position_updates",
            ),
        },
        sync=SyncConfig(anchor="observation.state", rate_hz=30, tolerance_ms=20),
    ),
    source="data/recordings/session.db",
    output=OutputConfig(format="hdf5", path="data/datasets/session.hdf5"),
)
assert config.recording_schema.action["action"].names == joints
assert config.recording_schema.action["action"].source_kind == "joint_position_updates"
```

## Timestamps and commanded targets

`sync.anchor` names an output feature, not a raw stream. The fixed-rate timeline
starts at that feature's first timestamp inside the episode and stops at its
last timestamp. `sync.rate_hz` must be positive.

Snapshot features choose the nearest recorded sample. The effective tolerance
is the smaller of `sync.tolerance_ms` and `quality.max_alignment_error_ms`.
There is no implicit next-frame action shift: observation and action are both
evaluated at the same dataset timestamp, according to their source semantics.

`joint_position_updates` requires JointState position updates with unique
configured joint names. DataPrep reads commanded command history before episode
start, retains each joint's last commanded target when a sparse update omits it,
and applies only updates at or before each dataset timestamp. Future commands
and measured joint state do not initialize missing commanded targets. Every
configured joint needs an commanded target before a complete frame can be built.
Holding an commanded target between commands is normal command semantics and
does not mark a frame as filled.

## Episode selection and quality

The default `episodes.extractor` is `episode_status`, using the `status` stream.
Its versioned JSON events provide episode boundaries from their `ts` field and
carry task labels. Saved episodes are exported; discarded episodes are excluded.
An episode still open at end of recording is reported as incomplete and excluded.
A later `start` event closes a prior pending episode as successful at that time.
For recordings without status events, `extractor="ranges"` accepts explicit
`[start, end]` timestamp pairs; these ranges do not supply task labels.

`quality.mode` defaults to `strict`. A saved episode is rejected if a required
fixed-rate target cannot be aligned, a selected feature fails validation, or a
camera fails the configured source-rate/gap checks. Defaults are
`min_source_rate_ratio=0.95`, `max_camera_gap_ms=100`, and
`max_alignment_error_ms=20`. Camera checks use the requested dataset rate.

`inspect --verbose` shows the first ten camera misses per episode. Each miss
identifies a video feature, its stream and the target time in seconds. Inspect
JSON and dataset sidecars retain these in `camera_misses` and count additional
misses in `omitted_camera_misses`. Compare `nearest_error_ms` with `tolerance_ms`.
The distance is `null` for an empty stream. Misses include targets resolved by
fill and targets omitted from output. A miss alone does not establish its cause.

In `fill` mode, an out-of-tolerance snapshot can reuse its latest sample at or
before the target. Targets without an eligible source candidate are omitted
rather than fabricated. Schema validation still applies: a selected target
vector with missing joints rejects the episode. A frame using this fallback
has `complementary_info.is_filled=True`; other frames have `False`. There is
currently no age limit on this snapshot fallback or on held commanded targets.
The camera-gap setting does not impose a fill-age limit.

Quality reports include expected/emitted/filled frame counts, source camera
rates and maximum gaps, alignment errors, and rejection reasons. Export
excludes invalid saved episodes and raises an error if none remain.

Use `dimos imitation inspect /path/to/recording --verbose` for per-episode
camera and command timing or `--json` for the unrounded values in `quality`.
These diagnostics use the frames selected for emitted samples and do not
affect acceptance.

- `max_camera_spread_ms` is the largest difference between the earliest and
  latest selected video timestamps **within one sample**. Views 15 ms before
  and after the target are 30 ms apart. Without a sample containing at least
  two distinct video streams, the value is `null` and the CLI omits the row.
- `reused_video_frames` counts how often each video stream supplies the same
  source frame as in the previous emitted sample. Multiple features from one
  stream count once. Reuse can happen within tolerance or during fill.
  The CLI shows the total across streams.
- `max_command_age_ms` gives the maximum age for each `joint_position_updates`
  feature across its configured joints and emitted samples. Age is the dataset
  timestamp minus the joint's last recorded update time, in milliseconds.
  Repeating a value refreshes that joint’s time. Starting an episode or
  updating another joint leaves it unchanged.
  The CLI shows the maximum across features, including a measured zero. With
  no emitted held commands the map is empty and the CLI omits the row.

## Export and provenance

Use `dimos imitation prepare /path/to/recording --output /path/to/new-dataset`
for LeRobot export from a collection directory. For a custom config or HDF5
output, use `run_dataprep(config)` in [build.py](/packages/dimos-imitation/python/dimos/imitation/dataprep/build.py):

```python no-result
from pathlib import Path

from dimos.imitation.dataprep.build import inspect_recording, run_dataprep
from dimos.imitation.dataprep.schema import DataPrepConfig, OutputConfig

config = DataPrepConfig.model_validate_json(Path("/path/to/config.json").read_text())
config.source = "/path/to/session.db"
config.output = OutputConfig(format="hdf5", path=Path("/path/to/session.hdf5"))
report = inspect_recording(config.source, config=config)
dataset = run_dataprep(config)
```

HDF5 export requires `h5py` and a nonempty task label on every exported episode.
It stores each episode under `/episodes/episode_NNNNNN`, with `observation/`,
`action/`, and `complementary_info/is_filled` datasets. `timestamp` contains
float32 seconds relative to the episode's first emitted sample; the group's
`start_ts` retains that sample's absolute timestamp. Task indices and labels
are stored separately in the episode attributes and `/tasks`.

The sidecar is `<dataset-stem>.dimos_meta.json` beside an HDF5 file, or
`dimos_meta.json` inside a dataset directory. It records the source, explicit
feature schemas, synchronization and quality settings, quality reports,
exported episode boundaries/task labels, output format and metadata.
`fps` defaults to `sync.rate_hz` unless explicitly supplied in output metadata.

`dimos imitation inspect /path/to/session.hdf5` inspects the built dataset.
LeRobot output remains supported through the format-specific writer; choosing
a writer does not change the source feature or alignment contract.

Unlabeled explicit ranges use `output.metadata.default_task_label` (default
`"task"`) for dataset task metadata. Saved episode labels take precedence.
Fill-mode exports retain `complementary_info.is_filled` as a boolean feature.
MCAP inputs need no extra: the MCAP reader is a requirement of `dimos-core`.

Alignment keeps timestamps, validation results and numeric command history in
memory. It decodes video values as selected frames are emitted instead of
retaining every decoded image in the episode. Format writers have their own
buffering behavior; the HDF5 writer currently buffers an episode before writing
its datasets.


## LeRobot export

The isolated project delegates frame validation, video encoding, data files,
statistics, and dataset metadata to `LeRobotDataset`. DimOS maps aligned samples
to frames, preserves task labels and episode boundaries, and publishes the
completed dataset only after a successful export. Failed exports preserve an
existing dataset. Invalid frame dtype or shape is reported by LeRobot.

LeRobot conversion uses fixed policy-facing feature names; no rename config is
required. One numerical observation becomes `observation.state`, one action becomes
`action`, and image observations become `observation.images.<name>`. Multiple
numerical observations and actions use `observation.<name>` and `action.<name>`.
Names already following these conventions stay unchanged. Collisions are errors.
The same mapping applies to feature metadata and every frame. Source stream names
and HDF5 feature names remain unchanged.

`dimos_meta.json` retains the original declarations and records the computed
`feature_names` mapping for inspection. LeRobot training reads the actual dataset
features from `meta/info.json`, not this sidecar. Conversion does not concatenate
multiple vectors or make every policy support multiple state or action features.

Import dataset configuration and sample types from `dataprep.schema`, and
alignment functions from `dataprep.core`. The host adapter is in
`dataprep/formats/lerobot/adapter.py`. Native MCAP codec discovery belongs to
`McapStore`, with `decode_metadata=True` for trusted recordings.

The isolated project uses standard `test_*.py` names. CI discovers the whole
project directory, including new tests without a workflow change:

```bash
cd native/python/lerobot
uv run --frozen --group tests --with-editable ../../../packages/dimos-imitation/python pytest dimos_lerobot
```
