# Copyright 2026 Dimensional Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Unit tests for the pure DataPrep helpers in `core.py`.

No I/O: a tiny in-memory fake stands in for `SqliteStore`, exposing only the
surface the helpers touch (`stream(name)` → iterable of `.ts`/`.data` records,
with `.time_range(t0, t1)`). Keeps these fast and dependency-free.
"""

from __future__ import annotations

from collections.abc import Iterator
from dataclasses import dataclass
import json
from pathlib import Path
import subprocess
import sys
from typing import Any

import numpy as np
import pytest
from pytest_mock import MockerFixture

from dimos.imitation.dataprep import core
from dimos.imitation.dataprep.build import _write_dimos_meta, inspect_dataset, run_dataprep
from dimos.imitation.dataprep.core import (
    extract_episodes,
    inspect_episode_quality,
    inspect_episodes,
    is_image_array,
    iter_episode_samples,
    resolve_field,
    summarize_lengths,
)
from dimos.imitation.dataprep.schema import (
    DataPrepConfig,
    Episode,
    EpisodeExtractor,
    EpisodeQualityReport,
    EpisodeReport,
    FeatureSpec,
    OutputConfig,
    QualityConfig,
    RecordingSchema,
    Sample,
    SyncConfig,
)
from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.String import String


@pytest.mark.parametrize(
    ("arr", "expected"),
    [
        (np.zeros(8, np.float32), False),  # 1D proprio vector
        (np.zeros((48, 64), np.uint8), True),  # 2D grayscale image
        (np.zeros((48, 64, 3), np.uint8), True),  # RGB image
        (np.zeros((4, 4), np.float64), False),  # SE(3) pose matrix — not an image
        (np.zeros((3, 3), np.float32), False),  # rotation matrix
        (np.zeros((6, 1), np.float32), False),  # stacked force-torque
        (np.zeros((2, 7), np.float64), False),  # jacobian slice
    ],
)
def test_is_image_array_disambiguates_2d_by_dtype(arr: np.ndarray, expected: bool) -> None:
    # 2D float matrices stay low-dim; 2D integer frames are grayscale images.
    assert is_image_array(arr) is expected


def test_inspect_empty_recording_without_status_stream(tmp_path: Path) -> None:
    db_path = tmp_path / "empty.db"
    with SqliteStore(path=str(db_path)):
        pass

    info = inspect_dataset(db_path)

    assert info["streams"] == {}
    assert info["status_stream"] is None
    assert info["episodes"] == 0
    assert info["incomplete_episodes"] == []


def test_inspect_rejects_unknown_format(tmp_path: Path) -> None:
    with pytest.raises(ValueError, match="Cannot detect data format"):
        inspect_dataset(tmp_path / "unknown")


# ── fakes ────────────────────────────────────────────────────────────────────


@dataclass
class _Obs:
    ts: float
    data: Any


class _FakeStream:
    def __init__(self, obs: list[_Obs]) -> None:
        self._obs = sorted(obs, key=lambda o: o.ts)

    def __iter__(self):
        return iter(self._obs)

    def time_range(self, t0: float, t1: float) -> _FakeStream:
        return _FakeStream([o for o in self._obs if t0 <= o.ts <= t1])


class _FakeStore:
    def __init__(self, streams: dict[str, list[_Obs]]) -> None:
        self._streams = {k: _FakeStream(v) for k, v in streams.items()}

    def stream(self, name: str) -> _FakeStream:
        return self._streams.get(name, _FakeStream([]))

    def list_streams(self) -> list[str]:
        return list(self._streams)

    def stop(self) -> None:
        pass


def _status(events: list[tuple[float, str, str | None]]) -> list[_Obs]:
    return [
        _Obs(
            ts=ts,
            data=String(
                json.dumps(
                    {
                        "schema_version": 1,
                        "ts": ts,
                        "state": "idle",
                        "episodes_saved": 0,
                        "episodes_discarded": 0,
                        "last_event": event,
                        "task_label": label,
                    }
                )
            ),
        )
        for ts, event, label in events
    ]


def _feature(stream: str, field: str | None = "position") -> FeatureSpec:
    return FeatureSpec(stream=stream, field=field, dtype="float32", shape=(1,), names=["joint"])


# ── resolve_field ────────────────────────────────────────────────────────────


def test_resolve_field_attribute() -> None:
    @dataclass
    class Msg:
        position: list[float]

    arr = resolve_field(
        Msg(position=[1.0, 2.0, 3.0]),
        FeatureSpec(
            stream="x", field="position", dtype="float32", shape=(3,), names=["a", "b", "c"]
        ),
    )
    assert isinstance(arr, np.ndarray)
    np.testing.assert_array_equal(arr, np.array([1.0, 2.0, 3.0]))


def test_resolve_field_orders_joint_state_by_feature_names() -> None:
    arr = resolve_field(
        JointState(name=["joint_b", "joint_a"], position=[2.0, 1.0]),
        FeatureSpec(
            stream="state",
            field="position",
            dtype="float32",
            shape=(2,),
            names=["joint_a", "joint_b"],
        ),
    )

    np.testing.assert_array_equal(arr, np.array([1.0, 2.0]))


@pytest.mark.parametrize(
    ("field", "expected"),
    [("velocity", [1.0, 2.0]), ("effort", [3.0, 4.0])],
)
def test_resolve_field_orders_all_joint_state_vectors(field: str, expected: list[float]) -> None:
    state = JointState(
        name=["joint_b", "joint_a"],
        velocity=[2.0, 1.0],
        effort=[4.0, 3.0],
    )
    spec = FeatureSpec(
        stream="state",
        field=field,
        dtype="float32",
        shape=(2,),
        names=["joint_a", "joint_b"],
    )

    np.testing.assert_array_equal(resolve_field(state, spec), expected)


def test_resolve_field_rejects_duplicate_joint_names() -> None:
    with pytest.raises(ValueError, match="duplicate joint names"):
        resolve_field(
            JointState(name=["joint_a", "joint_a"], position=[1.0, 2.0]),
            FeatureSpec(
                stream="state",
                field="position",
                dtype="float32",
                shape=(1,),
                names=["joint_a"],
            ),
        )


def test_resolve_field_rejects_missing_configured_joint() -> None:
    with pytest.raises(ValueError, match="missing configured joints.*joint_b"):
        resolve_field(
            JointState(name=["joint_a"], position=[1.0]),
            FeatureSpec(
                stream="state",
                field="position",
                dtype="float32",
                shape=(2,),
                names=["joint_a", "joint_b"],
            ),
        )


def test_resolve_field_dict_payload() -> None:
    arr = resolve_field(
        {"q": [4, 5]},
        FeatureSpec(stream="x", field="q", dtype="float32", shape=(2,), names=["a", "b"]),
    )
    np.testing.assert_array_equal(arr, np.array([4, 5]))


def test_resolve_field_none_passthrough_ndarray() -> None:
    src = np.arange(6).reshape(2, 3)
    out = resolve_field(
        src, FeatureSpec(stream="x", dtype="float32", shape=(2, 3), names=["row", "column"])
    )
    assert out is src  # ndarray passes straight through


def test_resolve_field_none_unwraps_data_attr() -> None:
    @dataclass
    class Image:
        data: np.ndarray

    img = Image(data=np.ones((2, 2)))
    out = resolve_field(
        img, FeatureSpec(stream="x", dtype="float32", shape=(2, 2), names=["row", "column"])
    )
    np.testing.assert_array_equal(out, np.ones((2, 2)))


# ── extract_episodes: episode_status ─────────────────────────────────────────


def test_extract_start_save() -> None:
    store = _FakeStore({"status": _status([(1.0, "start", "pick"), (5.0, "save", None)])})
    eps = extract_episodes(store, EpisodeExtractor(status_stream="status"))
    assert len(eps) == 1
    assert eps[0].start_ts == 1.0 and eps[0].end_ts == 5.0
    assert eps[0].success is True
    assert eps[0].task_label == "pick"


def test_extract_discard_marks_failure() -> None:
    store = _FakeStore({"status": _status([(1.0, "start", None), (3.0, "discard", None)])})
    eps = extract_episodes(store, EpisodeExtractor(status_stream="status"))
    assert len(eps) == 1
    assert eps[0].success is False


def test_extract_auto_commit_on_restart() -> None:
    # start, then another start without save → first auto-commits (success=True)
    store = _FakeStore(
        {
            "status": _status(
                [
                    (1.0, "start", None),
                    (4.0, "start", None),
                    (8.0, "save", None),
                ]
            )
        }
    )
    eps = extract_episodes(store, EpisodeExtractor(status_stream="status"))
    assert len(eps) == 2
    assert eps[0].start_ts == 1.0 and eps[0].end_ts == 4.0 and eps[0].success is True
    assert eps[1].start_ts == 4.0 and eps[1].end_ts == 8.0


def test_extract_pending_at_eof_dropped() -> None:
    store = _FakeStore({"status": _status([(1.0, "start", None)])})
    eps = extract_episodes(store, EpisodeExtractor(status_stream="status"))
    assert eps == []


def test_inspect_pending_at_eof_reports_incomplete() -> None:
    store = _FakeStore({"status": _status([(1.0, "start", "unfinished")])})

    report = inspect_episodes(store, EpisodeExtractor(status_stream="status"))

    assert report.episodes == []
    assert len(report.incomplete) == 1
    assert report.incomplete[0].start_ts == 1.0
    assert report.incomplete[0].task_label == "unfinished"


def test_extract_init_and_unknown_are_noops() -> None:
    store = _FakeStore(
        {"status": _status([(0.5, "init", None), (1.0, "start", None), (5.0, "save", None)])}
    )
    eps = extract_episodes(store, EpisodeExtractor(status_stream="status"))
    assert len(eps) == 1


def test_extract_save_without_start_emits_nothing() -> None:
    store = _FakeStore({"status": _status([(2.0, "save", None)])})
    assert extract_episodes(store, EpisodeExtractor(status_stream="status")) == []


# ── extract_episodes: ranges ─────────────────────────────────────────────────


def test_extract_ranges() -> None:
    cfg = EpisodeExtractor(extractor="ranges", ranges=[(0.0, 1.0), (2.0, 3.0)])
    eps = extract_episodes(_FakeStore({}), cfg)
    assert [(e.start_ts, e.end_ts) for e in eps] == [(0.0, 1.0), (2.0, 3.0)]


def test_extract_ranges_empty() -> None:
    cfg = EpisodeExtractor(extractor="ranges", ranges=None)
    assert extract_episodes(_FakeStore({}), cfg) == []


# ── iter_episode_samples ─────────────────────────────────────────────────────


def _scalar_stream(values: list[tuple[float, float]]) -> list[_Obs]:
    """values = [(ts, scalar), ...] → messages with a `.position` 1-vector."""

    @dataclass
    class S:
        position: list[float]

    return [_Obs(ts=ts, data=S(position=[v])) for ts, v in values]


def test_sync_uses_same_frame_observation_and_applied_action() -> None:
    store = _FakeStore(
        {
            "js": _scalar_stream([(0.0, 10.0), (1.0, 11.0), (2.0, 12.0)]),
        }
    )
    ep = Episode(id="ep_0", start_ts=0.0, end_ts=2.0)
    streams = {
        "state": _feature("js"),
        "act": _feature("js"),
    }
    sync = SyncConfig(anchor="state", rate_hz=1.0, tolerance_ms=100.0)
    samples = list(
        iter_episode_samples(
            store,
            ep,
            streams,
            sync,
            QualityConfig(),
            obs_keys={"state"},
            action_keys={"act"},
        )
    )
    assert len(samples) == 3
    # action equals state at the same frame
    np.testing.assert_array_equal(samples[0].observation["state"], samples[0].action["act"])


def test_fill_preserves_grid_and_marks_held_frame() -> None:
    # anchor ticks every 1s, but the second stream has a big gap around t=1
    store = _FakeStore(
        {
            "anchor": _scalar_stream([(0.0, 0.0), (1.0, 0.0), (2.0, 0.0)]),
            "other": _scalar_stream([(0.0, 5.0), (2.0, 7.0)]),  # nothing near t=1
        }
    )
    ep = Episode(id="ep_0", start_ts=0.0, end_ts=2.0)
    streams = {
        "anchor": _feature("anchor"),
        "other": _feature("other"),
    }
    sync = SyncConfig(anchor="anchor", rate_hz=1.0, tolerance_ms=100.0)
    samples = list(
        iter_episode_samples(
            store,
            ep,
            streams,
            sync,
            QualityConfig(mode="fill"),
            obs_keys={"anchor", "other"},
        )
    )
    assert [round(s.ts) for s in samples] == [0, 1, 2]
    assert [bool(s.complementary_info["is_filled"][0]) for s in samples] == [False, True, False]
    np.testing.assert_array_equal(samples[1].observation["other"], [5.0])


def test_inspection_fails_if_a_recorded_stream_cannot_be_read(mocker: MockerFixture) -> None:
    """Only a stream that was never recorded counts as one without data."""
    store = _FakeStore({"anchor": _scalar_stream([(0.0, 0.0)])})
    mocker.patch.object(store, "stream", side_effect=TypeError("cannot be read"))

    with pytest.raises(TypeError, match="cannot be read"):
        inspect_episode_quality(
            store,
            Episode(id="ep_0", start_ts=0.0, end_ts=2.0),
            {"anchor": _feature("anchor")},
            SyncConfig(anchor="anchor", rate_hz=1.0, tolerance_ms=100.0),
            QualityConfig(),
        )


def test_strict_quality_rejects_missing_fixed_rate_slot() -> None:
    store = _FakeStore(
        {
            "anchor": _scalar_stream([(0.0, 0.0), (1.0, 1.0), (2.0, 2.0)]),
            "other": _scalar_stream([(0.0, 5.0), (2.0, 7.0)]),
        }
    )
    episode = Episode(id="ep_0", start_ts=0.0, end_ts=2.0)
    streams = {"anchor": _feature("anchor"), "other": _feature("other")}

    report = inspect_episode_quality(
        store,
        episode,
        streams,
        SyncConfig(anchor="anchor", rate_hz=1.0, tolerance_ms=20.0),
        QualityConfig(mode="strict"),
    )

    assert report.valid is False
    assert report.expected_frames == 3
    assert report.emitted_frames == 2
    assert "no complete aligned sample" in report.rejection_reasons[-1]

    samples = list(
        iter_episode_samples(
            store,
            episode,
            streams,
            SyncConfig(anchor="anchor", rate_hz=1.0, tolerance_ms=20.0),
            QualityConfig(mode="strict"),
        )
    )
    assert len(samples) == report.emitted_frames


@pytest.mark.parametrize("mode", ["strict", "fill"])
def test_camera_misses_include_simultaneous_views(mode: str) -> None:
    streams = {key: _video(f"{key}_cam") for key in ("front", "wrist", "overhead")}
    store = _FakeStore(
        {
            "front_cam": _tagged_frames([0, 1, 2]),
            "wrist_cam": _tagged_frames([0, 1.125, 2]),
            "overhead_cam": _tagged_frames([0, 2]),
        }
    )
    report = inspect_episode_quality(
        store,
        Episode(id="ep", start_ts=0, end_ts=2),
        streams,
        SyncConfig(anchor="front", rate_hz=1, tolerance_ms=50),
        QualityConfig(mode=mode, max_camera_gap_ms=2000, min_source_rate_ratio=0.5),
    )

    fill = mode == "fill"
    assert report.valid == fill
    assert (report.emitted_frames, report.filled_frames) == ((3, 1) if fill else (2, 0))
    # Strict alignment still stops measuring its maximum at the first failing view.
    assert report.max_alignment_error_ms == (1000 if fill else 125)
    misses = report.model_dump()["camera_misses"]
    assert [(miss["feature"], miss["stream"], miss["nearest_error_ms"]) for miss in misses] == [
        ("wrist", "wrist_cam", 125),
        ("overhead", "overhead_cam", 1000),
    ]
    assert all(miss["target_ts"] == 1 and miss["tolerance_ms"] == 20 for miss in misses)


def test_camera_misses_cap_evidence_and_preserve_unknown_distance() -> None:
    store = _FakeStore({"clock": _scalar_stream([(0, 0), (20, 0)]), "wrist": _tagged_frames([0])})
    report = inspect_episode_quality(
        store,
        Episode(id="ep", start_ts=0, end_ts=20),
        {"clock": _feature("clock"), "wrist": _video("wrist"), "empty": _video("empty")},
        SyncConfig(anchor="clock", rate_hz=1, tolerance_ms=10),
        QualityConfig(mode="fill"),
    )
    assert report.emitted_frames == 0
    assert len(report.camera_misses) == 10
    assert report.omitted_camera_misses == 21 + 20 - 10
    assert report.camera_misses[0].nearest_error_ms is None
    assert report.camera_misses[1].nearest_error_ms == 1000


def test_fill_quality_accepts_gap_and_reports_filled_slot() -> None:
    store = _FakeStore(
        {
            "anchor": _scalar_stream([(0.0, 0.0), (1.0, 1.0), (2.0, 2.0)]),
            "other": _scalar_stream([(0.0, 5.0), (2.0, 7.0)]),
        }
    )
    episode = Episode(id="ep_0", start_ts=0.0, end_ts=2.0)
    streams = {"anchor": _feature("anchor"), "other": _feature("other")}

    report = inspect_episode_quality(
        store,
        episode,
        streams,
        SyncConfig(anchor="anchor", rate_hz=1.0, tolerance_ms=20.0),
        QualityConfig(mode="fill"),
    )

    assert report.valid is True
    assert report.expected_frames == 3
    assert report.emitted_frames == 3
    assert report.filled_frames == 1

    samples = list(
        iter_episode_samples(
            store,
            episode,
            streams,
            SyncConfig(anchor="anchor", rate_hz=1.0, tolerance_ms=20.0),
            QualityConfig(mode="fill"),
        )
    )
    assert len(samples) == report.emitted_frames
    assert sum(bool(sample.complementary_info["is_filled"][0]) for sample in samples) == (
        report.filled_frames
    )


def _video(stream: str) -> FeatureSpec:
    return FeatureSpec(
        stream=stream, dtype="video", shape=(8, 8, 3), names=["height", "width", "channels"]
    )


def _tagged_frames(times: list[float]) -> list[_Obs]:
    return [_Obs(ts, np.full((8, 8, 3), tag, dtype=np.uint8)) for tag, ts in enumerate(times)]


@pytest.mark.parametrize(("left_ms", "spread_ms"), [(-15, 30), (15, 15)])
def test_camera_spread_distinguishes_equal_target_errors(left_ms: int, spread_ms: int) -> None:
    grid = [10 + frame_index / 30 for frame_index in range(4)]
    store = _FakeStore(
        {
            "overhead": _tagged_frames(grid),
            "left": _tagged_frames([ts + left_ms / 1000 for ts in grid]),
            "right": _tagged_frames([ts + 0.015 for ts in grid]),
            "commands": [
                _Obs(1, JointState(name=["left", "right", "gripper"], position=[1, 2, 0]))
            ],
        }
    )
    streams = {name: _video(name) for name in ("overhead", "left", "right")}
    streams["action"] = _held_action()
    episode = Episode(id="ep", start_ts=9.95, end_ts=10.15)
    sync = SyncConfig(anchor="overhead", rate_hz=30, tolerance_ms=20)

    report = inspect_episode_quality(store, episode, streams, sync, QualityConfig())

    assert report.valid, report.rejection_reasons
    assert report.emitted_frames == report.expected_frames == 4
    assert report.filled_frames == 0
    assert report.max_alignment_error_ms == pytest.approx(15)
    assert report.model_dump()["max_camera_spread_ms"] == pytest.approx(spread_ms)
    assert report.reused_video_frames == {"overhead": 0, "left": 0, "right": 0}


@pytest.mark.parametrize(
    ("quality", "tolerance_ms", "tags", "filled", "spread_ms"),
    [
        (QualityConfig(), 20, [0, 1, 1, 3], [False] * 4, 1000 / 60),
        (QualityConfig(mode="fill"), 10, [0, 0, 1, 3], [False, True, True, False], 1000 / 30),
    ],
)
def test_camera_timing_matches_emitted_frames(
    quality: QualityConfig, tolerance_ms: int, tags: list[int], filled: list[bool], spread_ms: float
) -> None:
    grid = [10 + frame_index / 30 for frame_index in range(4)]
    store = _FakeStore(
        {"top": _tagged_frames(grid), "side": _tagged_frames([10, 10.05, 10.09, 10.1])}
    )
    streams = {"top": _video("top"), "wrist": _video("side"), "copy": _video("side")}
    episode = Episode(id="ep", start_ts=10, end_ts=10.1)
    sync = SyncConfig(anchor="top", rate_hz=30, tolerance_ms=tolerance_ms)

    report = inspect_episode_quality(store, episode, streams, sync, quality)
    samples = list(iter_episode_samples(store, episode, streams, sync, quality))

    assert report.valid, report.rejection_reasons
    assert [sample.ts for sample in samples] == pytest.approx(grid)
    assert [sample.observation["wrist"][0, 0, 0] for sample in samples] == tags
    assert [sample.complementary_info["is_filled"].item() for sample in samples] == filled
    assert report.filled_frames == sum(filled)
    assert report.max_camera_spread_ms == pytest.approx(spread_ms)
    assert report.reused_video_frames == {"top": 0, "side": 1}


@pytest.mark.parametrize(
    ("source", "emitted", "spread"), [("missing", 0, None), ("top", 1, None), ("side", 1, 0.0)]
)
def test_camera_spread_needs_distinct_sources_in_valid_frames(
    source: str, emitted: int, spread: float | None
) -> None:
    # The malformed second anchor must exclude the 15 ms spread from that target.
    store = _FakeStore(
        {"top": [*_tagged_frames([10]), _Obs(10.04, None)], "side": _tagged_frames([10, 10.025])}
    )
    streams = {"anchor": _video("top"), "other": _video(source)}
    episode = Episode(id="ep", start_ts=10, end_ts=10.1)
    sync = SyncConfig(anchor="anchor", rate_hz=25, tolerance_ms=20)

    report = inspect_episode_quality(store, episode, streams, sync, QualityConfig())

    assert not report.valid
    assert report.emitted_frames == emitted
    assert report.max_camera_spread_ms == spread


def test_sync_missing_anchor_raises() -> None:
    ep = Episode(id="ep_0", start_ts=0.0, end_ts=1.0)
    streams = {"x": _feature("x")}
    sync = SyncConfig(anchor="not_there", rate_hz=1.0, tolerance_ms=10.0)
    with pytest.raises(ValueError, match="anchor"):
        list(iter_episode_samples(_FakeStore({}), ep, streams, sync, QualityConfig()))


def test_sync_empty_anchor_yields_nothing() -> None:
    store = _FakeStore({"a": []})
    ep = Episode(id="ep_0", start_ts=0.0, end_ts=1.0)
    streams = {"a": _feature("a")}
    sync = SyncConfig(anchor="a", rate_hz=1.0, tolerance_ms=10.0)
    assert list(iter_episode_samples(store, ep, streams, sync, QualityConfig())) == []


def _held_action(names: list[str] | None = None) -> FeatureSpec:
    if names is None:
        names = ["left", "right", "gripper"]
    return FeatureSpec(
        stream="commands",
        field="position",
        dtype="float32",
        shape=(len(names),),
        names=names,
        source_kind="joint_position_updates",
    )


@pytest.mark.parametrize(
    ("phase_ms", "first_label", "age_ms"), [(-3, 0, 3), (0, 0, 0), (3, -1, 1000 / 30 - 3)]
)
def test_command_age_tracks_emitted_labels_across_zero(
    phase_ms: int, first_label: int, age_ms: float
) -> None:
    period = 1 / 30
    phase_s = phase_ms / 1000
    names = [f"joint{joint_index}" for joint_index in range(14)]
    store = _FakeStore(
        {
            "camera": _tagged_frames([frame_index * period for frame_index in range(10)]),
            "commands": [
                _Obs(
                    command_index * period + phase_s,
                    JointState(name=names, position=[command_index] * len(names)),
                )
                for command_index in range(-1, 10)
            ],
        }
    )
    streams = {"camera": _video("camera"), "target": _held_action(names)}
    episode = Episode(id="ep", start_ts=0, end_ts=0.31)
    sync = SyncConfig(anchor="camera", rate_hz=30, tolerance_ms=20)

    report = inspect_episode_quality(store, episode, streams, sync, QualityConfig())
    samples = list(
        iter_episode_samples(store, episode, streams, sync, QualityConfig(), action_keys={"target"})
    )

    assert report.valid, report.rejection_reasons
    assert report.emitted_frames == report.expected_frames == 10
    assert report.max_alignment_error_ms == 0
    assert report.filled_frames == 0
    assert [sample.observation["camera"][0, 0, 0] for sample in samples] == list(range(10))
    labels = [sample.action["target"].tolist() for sample in samples]
    assert labels == [[first_label + frame_index] * len(names) for frame_index in range(10)]
    assert report.model_dump()["max_command_age_ms"] == pytest.approx({"target": age_ms})


def test_command_age_follows_the_reconstructed_seed(mocker: MockerFixture) -> None:
    # Model a source that resolves the held anchor one nanosecond past the requested start.
    reconstruct = core._joint_position_updates
    mocker.patch.object(
        core,
        "_joint_position_updates",
        lambda messages, start_ts, stream, **kwargs: reconstruct(
            messages, start_ts + 1e-9, stream, **kwargs
        ),
    )
    store = _FakeStore({"commands": [_Obs(0, JointState(name=["left"], position=[2]))]})
    streams = {"target": _held_action(["left"])}
    episode = Episode(id="ep", start_ts=0, end_ts=1)
    sync = SyncConfig(anchor="target", rate_hz=1, tolerance_ms=0)

    report = inspect_episode_quality(store, episode, streams, sync, QualityConfig())
    samples = list(iter_episode_samples(store, episode, streams, sync, QualityConfig()))

    assert report.valid and report.emitted_frames == len(samples) == 1
    assert samples[0].observation["target"].tolist() == [2]
    assert report.max_command_age_ms == {"target": samples[0].ts * 1000}


def test_command_age_uses_only_projected_joints_in_emitted_frames() -> None:
    store = _FakeStore(
        {
            "camera": [*_tagged_frames([0, 0.04]), _Obs(0.08, None)],
            "commands": [
                _Obs(-600, JointState(name=["left", "right", "gripper"], position=[1, 2, 3])),
                _Obs(0, JointState(name=["left"], position=[4])),
                _Obs(0, JointState(name=["gripper"], position=[5])),
                _Obs(0.02, JointState(name=["other"], position=[6])),
            ],
        }
    )
    streams = {
        "camera": _video("camera"),
        "all": _held_action(),
        "grip": _held_action(["gripper"]),
    }
    episode = Episode(id="ep", start_ts=0, end_ts=0.08)
    sync = SyncConfig(anchor="camera", rate_hz=25, tolerance_ms=20)

    report = inspect_episode_quality(store, episode, streams, sync, QualityConfig())
    samples = list(
        iter_episode_samples(store, episode, streams, sync, QualityConfig(), action_keys={"all"})
    )

    assert not report.valid  # Malformed final image must not contribute another 40 ms.
    assert report.emitted_frames == len(samples) == 2
    assert [sample.action["all"].tolist() for sample in samples] == [[4, 2, 5], [4, 2, 5]]
    assert report.max_command_age_ms == pytest.approx({"all": 600040, "grip": 40})


def test_command_age_refreshes_only_the_repeated_joint(mocker: MockerFixture) -> None:
    store = _FakeStore(
        {
            "anchor": _scalar_stream([(10, 0), (10.125, 1)]),
            "commands": [
                _Obs(2, JointState(name=["left", "right"], position=[1, 2])),
                _Obs(9.875, JointState(name=["left"], position=[1])),
                _Obs(10.0625, JointState(name=["left"], position=[1])),
                _Obs(10.09375, JointState(name=["other"], position=[3])),
            ],
        }
    )
    streams = {
        "anchor": _feature("anchor"),
        "pair": _held_action(["right", "left"]),
        "left": _held_action(["left"]),
    }
    episode = Episode(id="ep", start_ts=10, end_ts=10.125)
    sync = SyncConfig(anchor="anchor", rate_hz=8, tolerance_ms=0)
    read = mocker.spy(store, "stream")

    report = inspect_episode_quality(store, episode, streams, sync, QualityConfig())

    assert read.call_args_list == [mocker.call("anchor"), mocker.call("commands")]
    assert report.valid and report.emitted_frames == 2
    assert report.max_command_age_ms == {"pair": 8125, "left": 125}


@pytest.mark.parametrize("sampling", ["nearest", "joint_position_hold"])
def test_obsolete_sampling_option_is_rejected(sampling):
    values = _held_action().model_dump()
    values["sampling"] = sampling
    with pytest.raises(
        ValueError,
        match="Extra inputs are not permitted",
    ):
        FeatureSpec(**values)


def test_saved_schema_rejects_conflicting_source_kinds():
    updates = _held_action()
    snapshot = FeatureSpec(**(updates.model_dump() | {"source_kind": "snapshot"}))
    with pytest.raises(ValueError, match="conflicting source kinds"):
        RecordingSchema.model_validate_json(
            json.dumps(
                {
                    "observation": {"state": snapshot.model_dump()},
                    "action": {"action": updates.model_dump()},
                }
            )
        )


def test_snapshots_can_align_forward_but_targets_remain_causal():
    store = _FakeStore(
        {
            "anchor": _scalar_stream([(10, 0), (11, 0)]),
            "measured": _scalar_stream([(10.01, 3), (10.99, 4)]),
            "commands": [
                _Obs(1, JointState(name=["left", "right", "gripper"], position=[1, 2, 0])),
                _Obs(10.001, JointState(name=["left"], position=[5])),
            ],
        }
    )
    streams = {
        "anchor": _feature("anchor"),
        "measured": _feature("measured"),
        "target": _held_action(),
    }
    episode = Episode(id="episode", start_ts=10, end_ts=11)
    sync = SyncConfig(anchor="anchor", rate_hz=1, tolerance_ms=20)

    report = inspect_episode_quality(store, episode, streams, sync, QualityConfig())
    samples = list(
        iter_episode_samples(
            store, episode, streams, sync, QualityConfig(), action_keys={"measured"}
        )
    )

    assert report.valid, report.rejection_reasons
    assert report.emitted_frames == len(samples) == 2
    assert report.max_alignment_error_ms == pytest.approx(10)
    np.testing.assert_array_equal([sample.action["measured"] for sample in samples], [[3], [4]])
    np.testing.assert_array_equal(
        [sample.observation["target"] for sample in samples], [[1, 2, 0], [5, 2, 0]]
    )


@pytest.mark.parametrize(
    ("source_kind", "expected"),
    [
        ("snapshot", [[3, 4], [5, 6]]),
        ("joint_position_updates", [[1, 2], [5, 6]]),
    ],
)
def test_joint_state_message_class_does_not_determine_source_semantics(source_kind, expected):
    store = _FakeStore(
        {
            "anchor": _scalar_stream([(0.0, 0), (0.1, 0)]),
            "joints": [
                _Obs(-0.1, JointState(name=["left", "right"], position=[1, 2])),
                _Obs(0.01, JointState(name=["left", "right"], position=[3, 4])),
                _Obs(0.1, JointState(name=["left", "right"], position=[5, 6])),
            ],
        }
    )
    streams = {
        "anchor": _feature("anchor"),
        "joints": FeatureSpec(
            stream="joints",
            field="position",
            dtype="float32",
            shape=(2,),
            names=["left", "right"],
            source_kind=source_kind,
        ),
    }

    samples = list(
        iter_episode_samples(
            store,
            Episode(id="episode", start_ts=0.0, end_ts=0.1),
            streams,
            SyncConfig(anchor="anchor", rate_hz=10, tolerance_ms=20),
            QualityConfig(),
        )
    )

    np.testing.assert_array_equal([sample.observation["joints"] for sample in samples], expected)


def test_shared_update_source_is_read_once_for_multiple_projections(mocker):
    store = _FakeStore(
        {
            "anchor": _scalar_stream([(10, 0)]),
            "commands": [
                _Obs(1, JointState(name=["left", "right", "gripper"], position=[1, 2, 0]))
            ],
        }
    )
    read = mocker.spy(store, "stream")
    streams = {
        "anchor": _feature("anchor"),
        "all": _held_action(),
        "gripper": FeatureSpec(
            **(_held_action().model_dump() | {"names": ["gripper"], "shape": (1,)})
        ),
    }
    samples = list(
        iter_episode_samples(
            store,
            Episode(id="episode", start_ts=10, end_ts=10),
            streams,
            SyncConfig(anchor="anchor", rate_hz=1, tolerance_ms=20),
            QualityConfig(),
        )
    )
    assert read.call_args_list == [mocker.call("anchor"), mocker.call("commands")]
    np.testing.assert_array_equal(samples[0].observation["all"], [1, 2, 0])
    np.testing.assert_array_equal(samples[0].observation["gripper"], [0])


def test_held_action_uses_causal_recording_history_across_episodes():
    store = _FakeStore(
        {
            "anchor": _scalar_stream([(10.0, 0.0), (11.0, 0.0), (12.0, 0.0), (20.0, 0.0)]),
            "commands": [
                _Obs(1.0, JointState(name=["right", "left"], position=[2.0, 1.0])),
                _Obs(2.0, JointState(name=["gripper"], position=[0.0])),
                _Obs(10.0, JointState(name=["gripper"], position=[1.0])),
                _Obs(10.01, JointState(name=["left"], position=[3.0])),
                _Obs(12.0, JointState(name=["gripper", "right", "left"], position=[0.0, 5.0, 4.0])),
            ],
        }
    )
    streams = {"anchor": _feature("anchor"), "action": _held_action()}
    sync = SyncConfig(anchor="anchor", rate_hz=1.0, tolerance_ms=20)
    for start, end, expected, age_ms in [
        (10.0, 12.0, [[1, 2, 1], [3, 2, 1], [4, 5, 0]], 10_000),
        (20.0, 20.0, [[4, 5, 0]], 8_000),
    ]:
        episode = Episode(id="episode", start_ts=start, end_ts=end)
        report = inspect_episode_quality(store, episode, streams, sync, QualityConfig())
        samples = list(
            iter_episode_samples(
                store,
                episode,
                streams,
                sync,
                QualityConfig(),
                action_keys={"action"},
            )
        )
        assert report.valid, report.rejection_reasons
        assert report.emitted_frames == len(samples) == len(expected)
        assert report.filled_frames == 0
        assert report.max_alignment_error_ms == 0
        np.testing.assert_array_equal([sample.action["action"] for sample in samples], expected)
        assert report.max_command_age_ms == {"action": age_ms}


def test_held_action_does_not_initialize_from_future_commands():
    store = _FakeStore(
        {
            "anchor": _scalar_stream([(10.0, 0.0), (11.0, 0.0)]),
            "commands": [
                _Obs(1.0, JointState(name=["left", "right"], position=[1.0, 2.0])),
                _Obs(10.001, JointState(name=["gripper"], position=[1.0])),
            ],
        }
    )
    streams = {"anchor": _feature("anchor"), "action": _held_action()}
    sync = SyncConfig(anchor="anchor", rate_hz=1, tolerance_ms=20)
    episode = Episode(id="episode", start_ts=10, end_ts=11)
    report = inspect_episode_quality(store, episode, streams, sync, QualityConfig())
    samples = list(iter_episode_samples(store, episode, streams, sync, QualityConfig()))
    assert not report.valid
    assert report.emitted_frames == len(samples) == 1
    assert "gripper" in " ".join(report.rejection_reasons)
    assert "10.0" in " ".join(report.rejection_reasons)
    assert samples[0].ts == 11


@pytest.mark.parametrize(
    "message, reason",
    [
        (JointState(name=["left", "left"], position=[1, 2]), "duplicate"),
        (JointState(name=["left"], position=[]), "names but"),
        (JointState(name=["left"], position=[float("nan")]), "non-finite"),
        ({"position": [1]}, "JointState"),
    ],
)
def test_held_action_rejects_malformed_updates_even_between_samples(message, reason):
    store = _FakeStore(
        {
            "anchor": _scalar_stream([(10.0, 0.0)]),
            "commands": [
                _Obs(1, message),
                _Obs(2, JointState(name=["left", "right", "gripper"], position=[1, 2, 0])),
            ],
        }
    )
    streams = {"anchor": _feature("anchor"), "action": _held_action()}
    episode = Episode(id="episode", start_ts=10, end_ts=10)
    sync = SyncConfig(anchor="anchor", rate_hz=1, tolerance_ms=20)
    report = inspect_episode_quality(store, episode, streams, sync, QualityConfig())
    assert not report.valid
    assert reason in " ".join(report.rejection_reasons)
    with pytest.raises(ValueError, match=reason):
        list(iter_episode_samples(store, episode, streams, sync, QualityConfig()))


def test_nearest_validates_selected_samples_not_unused_partial_messages():
    store = _FakeStore(
        {
            "anchor": _scalar_stream([(10.0, 0.0), (11.0, 0.0)]),
            "commands": [
                _Obs(10, JointState(name=["joint"], position=[1])),
                _Obs(10.5, JointState(name=[], position=[])),
                _Obs(11, JointState(name=["joint"], position=[2])),
            ],
        }
    )
    streams = {"anchor": _feature("anchor"), "action": _feature("commands")}
    episode = Episode(id="episode", start_ts=10, end_ts=11)
    sync = SyncConfig(anchor="anchor", rate_hz=1, tolerance_ms=20)
    report = inspect_episode_quality(store, episode, streams, sync, QualityConfig())
    samples = list(iter_episode_samples(store, episode, streams, sync, QualityConfig()))
    assert report.valid, report.rejection_reasons
    assert report.emitted_frames == len(samples) == 2
    assert report.max_command_age_ms == {}


def test_held_action_without_history_reports_missing_joints_and_emits_nothing():
    store = _FakeStore({"anchor": _scalar_stream([(10.0, 0.0)])})
    streams = {"anchor": _feature("anchor"), "action": _held_action()}
    episode = Episode(id="episode", start_ts=10, end_ts=10)
    sync = SyncConfig(anchor="anchor", rate_hz=1, tolerance_ms=20)

    report = inspect_episode_quality(store, episode, streams, sync, QualityConfig())

    assert not report.valid
    assert report.expected_frames == 1
    assert report.emitted_frames == 0
    assert report.max_command_age_ms == {}
    assert "['left', 'right', 'gripper']" in report.rejection_reasons[0]
    assert list(iter_episode_samples(store, episode, streams, sync, QualityConfig())) == []


def test_held_actions_do_not_relax_camera_rate_or_gap_checks():
    image = {"data": np.zeros((8, 8, 3), dtype=np.uint8)}
    store = _FakeStore(
        {
            "camera": [_Obs(10, image), _Obs(10.1, image), _Obs(10.3, image)],
            "commands": [
                _Obs(
                    1,
                    JointState(
                        name=["left", "right", "gripper"],
                        position=[1, 2, 0],
                    ),
                )
            ],
        }
    )
    streams = {
        "camera": FeatureSpec(
            stream="camera",
            field="data",
            dtype="video",
            shape=(8, 8, 3),
            names=["height", "width", "channels"],
        ),
        "action": _held_action(),
    }
    episode = Episode(id="episode", start_ts=10, end_ts=10.3)
    sync = SyncConfig(anchor="camera", rate_hz=30, tolerance_ms=20)

    report = inspect_episode_quality(store, episode, streams, sync, QualityConfig())
    samples = list(iter_episode_samples(store, episode, streams, sync, QualityConfig()))

    assert not report.valid
    assert report.source_rates_hz["camera"] == pytest.approx(2 / 0.3)
    assert report.max_gaps_ms["camera"] == pytest.approx(200)
    reasons = " ".join(report.rejection_reasons)
    assert "source rate" in reasons
    assert "maximum source gap" in reasons
    assert report.emitted_frames == len(samples)


@pytest.mark.parametrize(
    "changes",
    [
        {"field": "velocity"},
        {"field": None},
        {"dtype": "video", "shape": (2, 2, 3)},
        {"names": ["left", "left", "gripper"]},
    ],
)
def test_held_action_requires_named_position_vector(changes):
    values = dict(
        stream="commands",
        field="position",
        dtype="float32",
        shape=(3,),
        names=["left", "right", "gripper"],
        source_kind="joint_position_updates",
    )
    with pytest.raises(ValueError):
        FeatureSpec(**(values | changes))


# ── summarize_lengths ────────────────────────────────────────────────────────


def test_summarize_lengths_uniform() -> None:
    assert summarize_lengths([5, 5, 5]) == {"min": 5, "max": 5, "mean": 5.0, "uniform": True}


def test_summarize_lengths_varied() -> None:
    s = summarize_lengths([2, 4, 6])
    assert s == {"min": 2, "max": 6, "mean": 4.0, "uniform": False}


def test_summarize_lengths_empty() -> None:
    assert summarize_lengths([]) == {"min": 0, "max": 0, "mean": 0.0, "uniform": True}


# ── dimos_meta sidecar ───────────────────────────────────────────────────────


def test_dimos_meta_records_sync_and_quality(tmp_path: Path) -> None:
    cfg = DataPrepConfig(
        recording_schema=RecordingSchema(
            observation={"state": _feature("js")},
            action={"action": _feature("js")},
            sync=SyncConfig(anchor="state", rate_hz=14.0, tolerance_ms=80.0),
        ),
        source="s.db",
        output=OutputConfig(format="lerobot", path=tmp_path, metadata={"fps": 14}),
    )
    _write_dimos_meta(tmp_path, cfg, episodes=[], quality_reports=[])

    meta = json.loads((tmp_path / "dimos_meta.json").read_text())
    assert meta["quality"]["mode"] == "strict"
    assert meta["source"] == "s.db"


def test_dimos_meta_beside_file_for_hdf5(tmp_path: Path) -> None:
    """hdf5 writer returns a FILE path; the sidecar must land beside it, not
    inside it (which would treat the .hdf5 file as a directory and crash)."""
    ds_file = tmp_path / "session.hdf5"
    ds_file.write_bytes(b"\x89HDF\r\n")  # stand-in for a real .hdf5
    cfg = DataPrepConfig(source="s.db", output=OutputConfig(format="hdf5", path=ds_file))

    _write_dimos_meta(ds_file, cfg, episodes=[], quality_reports=[])

    sidecar = tmp_path / "session.dimos_meta.json"
    assert sidecar.exists()  # beside the file, not session.hdf5/dimos_meta.json
    assert json.loads(sidecar.read_text())["format"] == "hdf5"


def test_run_dataprep_rejects_shared_obs_action_key() -> None:
    """A name in both obs and action would silently drop the obs feature when the
    two maps merge; run_dataprep must reject it before opening the store."""
    cfg = DataPrepConfig(
        recording_schema=RecordingSchema(
            observation={"joints": _feature("joint_state")},
            action={"joints": _feature("joint_state")},
        ),
        source="nonexistent.db",
    )
    with pytest.raises(ValueError, match="share feature name"):
        run_dataprep(cfg)


def test_run_dataprep_rejects_empty_recorded_stream_before_writer(mocker, tmp_path: Path) -> None:
    store = mocker.MagicMock()
    store.list_streams.return_value = ["color_image", "joint_state", "status"]
    stream_counts = {"color_image": 0, "joint_state": 20}
    store.stream.side_effect = lambda name: mocker.MagicMock(
        count=mocker.Mock(return_value=stream_counts[name])
    )
    mocker.patch("dimos.imitation.dataprep.build._open_recording", return_value=store)
    mocker.patch(
        "dimos.imitation.dataprep.build.inspect_episodes",
        return_value=EpisodeReport(episodes=[Episode(id="ep_0", start_ts=1.0, end_ts=2.0)]),
    )
    writer = mocker.Mock(return_value=tmp_path)
    cfg = DataPrepConfig(
        recording_schema=RecordingSchema(
            observation={
                "wrist": FeatureSpec(
                    stream="color_image",
                    field="data",
                    dtype="video",
                    shape=(2, 2, 3),
                    names=["height", "width", "channels"],
                ),
                "state": _feature("joint_state"),
            },
            sync=SyncConfig(anchor="wrist", rate_hz=30.0, tolerance_ms=20.0),
        ),
        source="recording.db",
        output=OutputConfig(format="hdf5", path=tmp_path / "dataset.hdf5"),
    )

    with pytest.raises(RuntimeError, match="stream 'color_image' has no episode data"):
        run_dataprep(cfg, writer=writer)

    writer.assert_not_called()
    store.stop.assert_called_once_with()


def test_run_dataprep_excludes_only_invalid_episode(mocker, tmp_path: Path) -> None:
    store = mocker.MagicMock()
    store.list_streams.return_value = ["joint_state", "status"]
    mocker.patch("dimos.imitation.dataprep.build._open_recording", return_value=store)
    episodes = [
        Episode(id="bad", start_ts=0.0, end_ts=1.0, task_label="pick"),
        Episode(id="good", start_ts=2.0, end_ts=3.0, task_label="pick"),
    ]
    mocker.patch(
        "dimos.imitation.dataprep.build.inspect_episodes",
        return_value=EpisodeReport(episodes=episodes),
    )
    mocker.patch(
        "dimos.imitation.dataprep.build.inspect_episode_quality",
        side_effect=[
            EpisodeQualityReport(
                episode_id="bad",
                valid=False,
                mode="strict",
                rejection_reasons=["missing frame"],
            ),
            EpisodeQualityReport(episode_id="good", valid=True, mode="strict"),
        ],
    )
    sample = Sample(
        ts=2.0,
        episode_id="good",
        observation={"state": np.asarray([1.0], dtype=np.float32)},
        action={},
        task_label="pick",
        complementary_info={"is_filled": np.asarray([False])},
    )
    aligned = mocker.patch(
        "dimos.imitation.dataprep.build.iter_episode_samples", return_value=iter([sample])
    )
    received: list[Sample] = []

    def writer(samples, _output):
        received.extend(samples)
        return tmp_path

    config = DataPrepConfig(
        recording_schema=RecordingSchema(
            observation={"state": _feature("joint_state")},
            sync=SyncConfig(anchor="state", rate_hz=1.0, tolerance_ms=20.0),
        ),
        source="recording.db",
        output=OutputConfig(format="hdf5", path=tmp_path / "dataset.hdf5"),
    )

    run_dataprep(config, writer=writer)

    assert [value.episode_id for value in received] == ["good"]
    assert aligned.call_args.kwargs["episode"].id == "good"
    reports = json.loads((tmp_path / "dimos_meta.json").read_text())["quality_reports"]
    assert [(report["episode_id"], report["valid"]) for report in reports] == [
        ("bad", False),
        ("good", True),
    ]


def test_episode_boundaries_use_document_time_instead_of_reception_time():
    values = _status([(12.0, "start", "pick"), (13.0, "save", "pick")])
    store = _FakeStore({"status": [_Obs(ts=99.0, data=v.data) for v in values]})
    episodes = extract_episodes(store, EpisodeExtractor())
    assert [(e.start_ts, e.end_ts, e.task_label) for e in episodes] == [(12.0, 13.0, "pick")]


def test_sqlite_inspection_does_not_require_optional_mcap(tmp_path):
    source = tmp_path / "recording.db"
    script = """
import json
import sys
sys.modules["mcap"] = None
sys.modules["mcap.reader"] = None
from dimos.imitation.dataprep.build import inspect_recording
from dimos.memory.store.sqlite import SqliteStore
with SqliteStore(path=sys.argv[1]):
    pass
print(json.dumps(inspect_recording(sys.argv[1])))
"""

    result = subprocess.run(
        [sys.executable, "-c", script, str(source)], capture_output=True, text=True
    )

    assert result.returncode == 0, result.stderr
    assert json.loads(result.stdout.strip().splitlines()[-1])["format"] == "recording"


# -- example config -----------------------------------------------------------


# The joints the WebXR xArm7 teleop's coordinator reports.
_WEBXR_XARM7_JOINTS = [*(f"arm/joint{i}" for i in range(1, 8)), "arm/drive_joint"]


def _webxr_xarm7_recording(*, jitter_s: float) -> _FakeStore:
    joints = _WEBXR_XARM7_JOINTS
    image = {"data": np.zeros((480, 640, 3), dtype=np.uint8)}
    images = [_Obs(10.0 + k / 28.0, image) for k in range(57)]
    images[2] = _Obs(images[2].ts + jitter_s, image)
    states = [
        _Obs(9.9 + k / 100.0, JointState(name=joints, position=[float(k)] * len(joints)))
        for k in range(221)
    ]
    return _FakeStore(
        {
            "color_image": images,
            "coordinator_joint_state": states,
            "status": _status([(10.0, "start", "pick"), (12.0, "save", "pick")]),
        }
    )


def _example_config(tmp_path: Path) -> DataPrepConfig:
    path = Path(__file__).with_name("example_config.json")
    config = DataPrepConfig.model_validate_json(path.read_text())
    return config.model_copy(
        update={
            "source": "recording.db",
            "output": OutputConfig(format="hdf5", path=tmp_path / "dataset.hdf5"),
        }
    )


def test_example_config_names_match_the_webxr_xarm7_recording(tmp_path: Path) -> None:
    config = _example_config(tmp_path)
    joints = _WEBXR_XARM7_JOINTS

    assert config.recording_schema.observation["joint_state"].names == joints
    assert config.recording_schema.action["joint_target"].names == joints


def test_example_config_builds_the_webxr_xarm7_recording(mocker, tmp_path: Path) -> None:
    config = _example_config(tmp_path)
    mocker.patch(
        "dimos.imitation.dataprep.build._open_recording",
        return_value=_webxr_xarm7_recording(jitter_s=0.025),
    )
    received: list[Sample] = []

    def writer(samples: Iterator[Sample], _output: OutputConfig) -> Path:
        received.extend(samples)
        return tmp_path

    run_dataprep(config, writer=writer)

    assert config.recording_schema.quality.mode == "fill"
    assert len(received) > 20
    assert received[0].observation["joint_state"].shape == (8,)
    assert any(bool(sample.complementary_info["is_filled"][0]) for sample in received)


def test_example_config_in_strict_mode_rejects_one_late_image(mocker, tmp_path: Path) -> None:
    config = _example_config(tmp_path)
    config.recording_schema.quality = QualityConfig(mode="strict")
    mocker.patch(
        "dimos.imitation.dataprep.build._open_recording",
        return_value=_webxr_xarm7_recording(jitter_s=0.025),
    )

    with pytest.raises(RuntimeError, match="failed dataset validation"):
        run_dataprep(config, writer=mocker.Mock(return_value=tmp_path))


@pytest.mark.parametrize(
    ("last_timestamp", "expected"),
    [(10.066666666, [0, 1, 2]), (10.06, [0, 1])],
)
def test_alignment_endpoint_respects_source_timestamp_precision(last_timestamp, expected):
    store = _FakeStore({"js": _scalar_stream([(10, 0), (10.033333333, 1), (last_timestamp, 2)])})
    samples = list(
        iter_episode_samples(
            store,
            Episode(id="episode", start_ts=10, end_ts=10.1),
            {"state": _feature("js")},
            SyncConfig(anchor="state", rate_hz=30, tolerance_ms=20),
            QualityConfig(),
            obs_keys={"state"},
            action_keys=set(),
        )
    )
    assert [sample.observation["state"].item() for sample in samples] == expected


@pytest.mark.parametrize(
    ("events", "counts"),
    [
        ([(1.0, "start", "pick")], "0 saved, 0 discarded, 1 incomplete"),
        ([(1.0, "start", "pick"), (2.0, "discard", "pick")], "0 saved, 1 discarded, 0 incomplete"),
        ([], "0 saved, 0 discarded, 0 incomplete"),
    ],
)
@pytest.mark.parametrize("status_stream", ["status", "custom_status"])
def test_prepare_explains_unsaved_episodes(tmp_path, mocker, events, counts, status_stream):
    store = _FakeStore({status_stream: _status(events)})
    mocker.patch("dimos.imitation.dataprep.build._open_recording", return_value=store)
    config = DataPrepConfig(
        source="recording.db",
        recording_schema=RecordingSchema(episodes=EpisodeExtractor(status_stream=status_stream)),
        output=OutputConfig(path=tmp_path / "dataset"),
    )

    with pytest.raises(RuntimeError) as caught:
        run_dataprep(config)

    assert str(caught.value) == (
        f"No saved episodes in 'recording.db'. {counts}. "
        "Finish and save at least one episode before preparing the dataset."
    )
    assert not config.output.path.exists()


@pytest.mark.parametrize(
    ("extractor", "message"),
    [
        (
            EpisodeExtractor(status_stream="custom_status"),
            "Episode status stream 'custom_status' is missing.",
        ),
        (
            EpisodeExtractor(extractor="ranges"),
            "using extractor='ranges'. No episode ranges were configured.",
        ),
    ],
)
def test_prepare_explains_missing_episode_boundaries(tmp_path, extractor, message):
    source = tmp_path / "recording.db"
    with SqliteStore(path=str(source)):
        pass
    config = DataPrepConfig(
        source=str(source),
        recording_schema=RecordingSchema(episodes=extractor),
        output=OutputConfig(path=tmp_path / "dataset"),
    )

    with pytest.raises(RuntimeError) as caught:
        run_dataprep(config)

    assert str(source) in str(caught.value)
    assert str(caught.value).endswith(message)
    assert not config.output.path.exists()
