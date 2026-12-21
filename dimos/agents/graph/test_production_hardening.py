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

"""Hermetic checks for graph-agent production hardening contracts."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from dimos.agents.graph.artifacts import default_scene_path, object_to_room_map
from dimos.agents.graph.enrich import enrich_index
from dimos.agents.graph.index import GraphIndex
from dimos.agents.graph.live_graph import LiveGraphBuilder, LiveGraphBuilderConfig
from dimos.agents.graph.memory_store import default_memory_dir, resolve_memory_dir
from dimos.agents.graph.observation import GraphDetection, GraphObservation
from dimos.agents.graph.replay_source import GraphReplaySource, GraphReplaySourceConfig
from dimos.mapping.metric.moshi555.paths import dimos_data, openeqa_tars
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat

_BLUEPRINTS_PY = Path(__file__).with_name("blueprints.py")


def _color(ts: float) -> Image:
    rgb = np.zeros((4, 4, 3), dtype=np.uint8)
    return Image.from_numpy(rgb, format=ImageFormat.RGB, ts=ts)


def test_live_blueprint_has_no_scannet_episode_defaults() -> None:
    # Avoid importing Agent/MCP stacks that start background loops; check source + configs.
    source = _BLUEPRINTS_PY.read_text(encoding="utf-8")
    assert "002-scannet-scene0709_00" not in source
    live_atom = LiveGraphBuilder.blueprint(
        live_wait_s=2.0,
        segment=True,
        use_artifact_centers=False,
        enrich=True,
        enrich_captions=True,
    ).blueprints[0]
    assert "fallback_episode" not in live_atom.kwargs
    assert "enrich_episode" not in live_atom.kwargs
    defaults = LiveGraphBuilderConfig()
    assert defaults.fallback_episode is None
    assert defaults.enrich_episode is None
    assert defaults.memory_scope is None


def test_replay_source_requires_episode_config() -> None:
    assert GraphReplaySourceConfig().episode is None
    replay_atom = GraphReplaySource.blueprint(use_artifact_centers=False).blueprints[0]
    assert "episode" not in replay_atom.kwargs
    source = GraphReplaySource()
    try:
        source.start()
        assert source._thread is None
    finally:
        source.stop()


def test_memory_dir_is_episode_scoped(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    monkeypatch.setattr(
        "dimos.agents.graph.memory_store.dimos_data",
        lambda: tmp_path,
    )
    live = default_memory_dir()
    ep_a = default_memory_dir(scope="002-scannet-scene0709_00")
    ep_b = default_memory_dir(scope="003-scannet-scene0762_00")
    assert live == tmp_path / "runs" / "m20-graph-agent" / "live" / "memory"
    assert ep_a != ep_b
    assert ep_a.name == "memory"
    assert "002-scannet-scene0709_00" in ep_a.parts
    assert "003-scannet-scene0762_00" in ep_b.parts
    assert resolve_memory_dir(None, scope="003-scannet-scene0762_00") == ep_b
    custom = resolve_memory_dir(tmp_path / "custom", scope="ignored")
    assert custom == tmp_path / "custom"


def test_builder_memory_scope_isolates_banks(tmp_path: Path) -> None:
    a = LiveGraphBuilder(
        persist=True,
        memory_scope="episode-a",
        memory_dir=str(tmp_path / "a"),
        enrich=False,
        segment=False,
    )
    b = LiveGraphBuilder(
        persist=True,
        memory_scope="episode-b",
        memory_dir=str(tmp_path / "b"),
        enrich=False,
        segment=False,
    )
    try:
        assert a._memory_dir != b._memory_dir
        a.ingest_observation(
            GraphObservation(
                frame_id=0,
                t=1.0,
                color=_color(1.0),
                detections=[
                    GraphDetection(label="oven", object_id=0, center=[1.0, 2.0, 0.5])
                ],
            )
        )
        assert a.restore_memory() is True
        assert b.restore_memory() is False
    finally:
        a.stop()
        b.stop()


def test_empty_streams_without_fallback_leave_index_empty(tmp_path: Path) -> None:
    builder = LiveGraphBuilder(
        persist=True,
        memory_dir=str(tmp_path),
        enrich=False,
        segment=False,
        live_wait_s=0.0,
        fallback_episode=None,
    )
    try:
        builder._log_if_idle()
        assert builder._index.has_frames() is False
        assert builder._index.snapshot()["stats"]["n_frames"] == 0
    finally:
        builder.stop()


def test_missing_pose_for_depth_lift_skips_without_crash(tmp_path: Path) -> None:
    builder = LiveGraphBuilder(
        persist=False,
        memory_dir=str(tmp_path),
        enrich=False,
        segment=False,
    )
    depth = Image.from_numpy(np.full((4, 4), 1200, dtype=np.uint16), format=ImageFormat.DEPTH16)
    try:
        builder.ingest_observation(
            GraphObservation(
                frame_id=0,
                t=1.0,
                color=_color(1.0),
                sparse_depth=depth,
                detections=[GraphDetection(label="cup", uv=(1, 1), bbox=(0, 0, 2, 2))],
            )
        )
        assert builder._index.has_frames() is False
    finally:
        builder.stop()


def test_corrupt_memory_reload_does_not_crash(tmp_path: Path) -> None:
    bad = tmp_path / "retrieval_index.json"
    bad.write_text("{not-json", encoding="utf-8")
    builder = LiveGraphBuilder(
        persist=True,
        memory_dir=str(tmp_path),
        enrich=False,
        segment=False,
    )
    try:
        assert builder.restore_memory() is False
        assert builder._index.has_frames() is False
    finally:
        builder.stop()


def test_enrich_without_episode_skips_rooms_not_wrong_labels(tmp_path: Path) -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[
                GraphDetection(label="cup", object_id=0, center=[1.0, 1.0, 1.0])
            ],
        )
    )
    summary = enrich_index(
        index,
        episode=None,
        captions=False,
        rooms=True,
        relations=False,
        work_dir=tmp_path,
    )
    assert summary["rooms"]["reason"] == "missing_episode"
    assert index.describe(0).get("room") in (None, {})


def test_object_to_room_map_prefers_room_objects() -> None:
    scene = {
        "rooms": [
            {"id": 0, "name": "kitchen", "place_ids": [7], "objects": [1]},
            {"id": 1, "name": "bath", "place_ids": [8], "objects": []},
        ],
        "object_place": {"1": 8, "2": 7},
    }
    mapped = object_to_room_map(scene)
    assert mapped[1]["name"] == "kitchen"
    assert mapped[2]["name"] == "kitchen"


def test_second_episode_config_resolves_local_scene() -> None:
    """Config-only second-episode smoke when another ScanNet tar is present."""
    tars = openeqa_tars()
    first = "002-scannet-scene0709_00"
    second = "003-scannet-scene0762_00"
    first_path = default_scene_path(first)
    second_path = default_scene_path(second)
    if not first_path.is_file():
        pytest.skip(f"first episode tar missing under {tars}")
    if not second_path.is_file():
        pytest.skip(f"only one episode available under {tars}; second smoke skipped")
    assert first_path != second_path
    assert second_path.name == f"{second}.tar"
    # Memory banks for the two episodes stay distinct under the same data root.
    assert default_memory_dir(scope=first) != default_memory_dir(scope=second)
    assert "002-scannet-scene0709_00" not in _BLUEPRINTS_PY.read_text(encoding="utf-8")
    _ = dimos_data()  # smoke that data root resolves
