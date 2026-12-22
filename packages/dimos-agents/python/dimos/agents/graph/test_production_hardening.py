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

"""Hermetic checks for the live M20 graph-agent production contracts."""

from __future__ import annotations

from collections.abc import Iterator, Sequence
from pathlib import Path

import numpy as np
import pytest

from dimos.agents.graph.blueprints.m20_graph_agent import m20_graph_agent
from dimos.agents.graph.enrich import enrich_captions, enrich_index, enrich_rooms
from dimos.agents.graph.index import GraphIndex
from dimos.agents.graph.memory_store import default_memory_dir, resolve_memory_dir
from dimos.agents.graph.modules.live_graph import LiveGraphBuilder, LiveGraphBuilderConfig
from dimos.agents.graph.observation import (
    GraphDetection,
    GraphObservation,
    pose_stamped_from_matrix,
    sparsify_depth,
)
from dimos.agents.graph.segment import OneFormerSegmenter, load_segmenter
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat

_GRAPH_DIR = Path(__file__).resolve().parent
_BLUEPRINTS_PY = _GRAPH_DIR / "blueprints" / "m20_graph_agent.py"


def _color(ts: float) -> Image:
    rgb = np.zeros((4, 4, 3), dtype=np.uint8)
    return Image.from_numpy(rgb, format=ImageFormat.RGB, ts=ts)


def iter_synthetic_observations(
    *,
    n_frames: int = 2,
    height: int = 8,
    width: int = 8,
    sparse_stride: int = 1,
    detections: Sequence[Sequence[GraphDetection]] | None = None,
    depth_mm: int = 1200,
) -> Iterator[GraphObservation]:
    k = np.array(
        [
            [float(width), 0.0, float(width) / 2.0],
            [0.0, float(height), float(height) / 2.0],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )
    for frame_id in range(n_frames):
        t = float(frame_id) + 1.0
        rgb = np.zeros((height, width, 3), dtype=np.uint8)
        rgb[:, :] = (10 + frame_id * 5, 20, 30)
        color = Image.from_numpy(rgb, format=ImageFormat.RGB, ts=t)
        depth = Image.from_numpy(
            np.full((height, width), int(depth_mm), dtype=np.uint16),
            format=ImageFormat.DEPTH16,
            ts=t,
        )
        if sparse_stride > 1:
            depth = sparsify_depth(depth, sparse_stride)
        matrix = np.eye(4, dtype=np.float64)
        matrix[0, 3] = float(frame_id) * 0.1
        pose = pose_stamped_from_matrix(matrix, ts=t)
        dets: list[GraphDetection] = []
        if detections is not None and frame_id < len(detections):
            dets = list(detections[frame_id])
        yield GraphObservation(
            frame_id=frame_id,
            t=t,
            color=color,
            pose=pose,
            sparse_depth=depth,
            detections=dets,
            color_intrinsic=np.asarray(k, dtype=np.float64),
            depth_intrinsic=np.asarray(k, dtype=np.float64),
        )


def _stub_inputs(module: LiveGraphBuilder, monkeypatch: pytest.MonkeyPatch) -> None:
    def _subscribe(_cb: object) -> object:
        return lambda: None

    for port in (
        module.color_image,
        module.odom,
        module.slam_odom,
        module.sparse_depth,
        module.color_camera_info,
        module.depth_camera_info,
    ):
        monkeypatch.setattr(port, "subscribe", _subscribe)


def test_live_blueprint_joins_vendor_m20_streams() -> None:
    source = _BLUEPRINTS_PY.read_text(encoding="utf-8")
    assert "m20_graph_agent_replay" not in source
    assert "GraphReplaySource" not in source
    solid = m20_graph_agent.solidify()
    assert solid.global_config_overrides.get("domain_id") == ""
    assert solid.global_config_overrides.get("serve_coordinator_rpc") is False
    assert "sparse_stride=1" in source
    assert "serve_coordinator_rpc=False" in source
    builder = "livegraphbuilder"
    assert solid.remapping_map.get((builder, "color_camera_info"), "color_camera_info") == (
        "front_camera_info"
    )
    assert solid.remapping_map.get((builder, "depth_camera_info"), "depth_camera_info") == (
        "front_camera_info"
    )
    names = {atom.name for atom in solid.active_blueprints}
    assert "frontcameradecoder" in names
    assert "bodyclouddepth" in names
    defaults = LiveGraphBuilderConfig()
    assert defaults.memory_scope is None
    assert defaults.enrich_rooms_backend == "stream"
    assert defaults.segmenter_backend == "oneformer"
    assert defaults.pose_is_optical is False
    live_atom = LiveGraphBuilder.blueprint(
        live_wait_s=2.0,
        segment=True,
        enrich=True,
        enrich_captions=True,
        enrich_rooms_backend="stream",
    ).blueprints[0]
    assert live_atom.kwargs.get("enrich_rooms_backend") == "stream"


def test_live_enrich_uses_stream_rooms() -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[GraphDetection(label="cup", object_id=0, center=[1.0, 1.0, 1.0])],
        )
    )
    assert enrich_rooms(index)["backend"] == "stream"


def test_memory_dir_defaults_to_live_bank(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> None:
    monkeypatch.setattr(
        "dimos.agents.graph.memory_store.dimos_write_data",
        lambda: tmp_path,
    )
    live = default_memory_dir()
    scoped = default_memory_dir(scope="run-a")
    assert live == tmp_path / "runs" / "m20-graph-agent" / "live" / "memory"
    assert scoped == tmp_path / "runs" / "m20-graph-agent" / "run-a" / "memory"
    assert resolve_memory_dir(None, scope="run-a") == scoped
    custom = resolve_memory_dir(tmp_path / "custom", scope="ignored")
    assert custom == tmp_path / "custom"


def test_builder_memory_scope_isolates_banks(tmp_path: Path) -> None:
    first_builder = LiveGraphBuilder(
        persist=True,
        memory_scope="run-a",
        memory_dir=str(tmp_path / "run-a"),
        enrich=False,
        segment=False,
    )
    second_builder = LiveGraphBuilder(
        persist=True,
        memory_scope="run-b",
        memory_dir=str(tmp_path / "run-b"),
        enrich=False,
        segment=False,
    )
    try:
        assert first_builder._memory_dir != second_builder._memory_dir
        first_builder.ingest_observation(
            GraphObservation(
                frame_id=0,
                t=1.0,
                color=_color(1.0),
                detections=[GraphDetection(label="oven", object_id=0, center=[1.0, 2.0, 0.5])],
            )
        )
        assert first_builder.restore_memory() is True
        assert second_builder.restore_memory() is False
    finally:
        first_builder.stop()
        second_builder.stop()


def test_empty_streams_leave_index_empty(tmp_path: Path) -> None:
    builder = LiveGraphBuilder(
        persist=True,
        memory_dir=str(tmp_path),
        enrich=False,
        segment=False,
        live_wait_s=0.0,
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
        builder.ingest_observation(
            GraphObservation(
                frame_id=0,
                t=1.0,
                color=_color(1.0),
                detections=[GraphDetection(label="oven", object_id=0, center=[1.0, 2.0, 0.5])],
            )
        )
        assert bad.read_text(encoding="utf-8") == "{not-json"
    finally:
        builder.stop()


def test_stream_rooms_enrich_without_tar(tmp_path: Path) -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[GraphDetection(label="cup", object_id=0, center=[1.0, 1.0, 1.0])],
        )
    )
    summary = enrich_rooms(index)
    assert summary["ran"] is True
    assert summary["backend"] == "stream"
    assert summary["n_rooms"] == 1
    assert index.describe(0).get("room", {}).get("name") == "room_0"
    again = GraphIndex()
    again.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[GraphDetection(label="cup", object_id=0, center=[2.0, 2.0, 1.0])],
        )
    )
    full = enrich_index(
        again,
        captions=False,
        rooms=True,
        rooms_backend="stream",
        relations=False,
        work_dir=tmp_path,
    )
    assert full["rooms"]["backend"] == "stream"
    assert again.describe(0)["room"]["name"] == "room_0"


def test_rooms_skip_backend_leaves_rooms_unset(tmp_path: Path) -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[GraphDetection(label="cup", object_id=0, center=[1.0, 1.0, 1.0])],
        )
    )
    summary = enrich_index(
        index,
        captions=False,
        rooms=True,
        rooms_backend="skip",
        relations=False,
        work_dir=tmp_path,
    )
    assert summary["rooms"]["reason"] == "rooms_skipped"
    assert index.describe(0).get("room") in (None, {})


def test_captions_use_live_hook(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[GraphDetection(label="cup", object_id=0, center=[1.0, 1.0, 1.0])],
        )
    )
    monkeypatch.setattr("dimos.agents.graph.captions.openai_api_key", lambda: None)
    summary = enrich_captions(index, require_api_key=True)
    assert summary["ran"] is False
    assert summary["reason"] == "missing_openai_api_key"
    assert summary["hook"] == "caption_keyframe"

    def fake_caption(i: int, t: float, b64: str) -> tuple[str, str]:
        return f"f{i}", f"live caption {t:.1f}"

    filled = enrich_captions(index, caption_fn=fake_caption, require_api_key=False)
    assert filled["ran"] is True
    assert filled["hook"] == "caption_keyframe"
    assert index.frame_summary(0)["caption"] == "live caption 1.0"


def test_segmenter_backend_is_pluggable() -> None:
    assert load_segmenter("none") is None
    assert load_segmenter("off") is None
    assert load_segmenter("not-a-real-backend") is None


def test_none_backend_can_start(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    builder = LiveGraphBuilder(
        persist=False,
        memory_dir=str(tmp_path),
        enrich=False,
        segment=True,
        segmenter_backend="none",
        live_wait_s=0.0,
    )
    _stub_inputs(builder, monkeypatch)
    try:
        builder.start()
        assert builder.ready() is True
    finally:
        builder.stop()


def test_start_loads_oneformer_weights(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
) -> None:
    loaded = {"ok": False}

    class _Ready(OneFormerSegmenter):
        def ensure_loaded(self) -> None:
            loaded["ok"] = True

        def detect(self, image: Image) -> list[GraphDetection]:
            del image
            return []

    monkeypatch.setattr(
        "dimos.agents.graph.modules.live_graph.load_segmenter",
        lambda backend: _Ready(),
    )
    builder = LiveGraphBuilder(
        persist=False,
        memory_dir=str(tmp_path),
        enrich=False,
        segment=True,
        segmenter_backend="oneformer",
        live_wait_s=0.0,
    )
    _stub_inputs(builder, monkeypatch)
    try:
        builder.start()
        assert loaded["ok"] is True
    finally:
        builder.stop()


def test_synthetic_stream_ingest_and_stream_rooms(tmp_path: Path) -> None:
    builder = LiveGraphBuilder(
        persist=True,
        memory_dir=str(tmp_path),
        enrich=False,
        segment=False,
        enrich_rooms_backend="stream",
    )
    try:
        dets = [
            [
                GraphDetection(
                    label="chair",
                    object_id=0,
                    uv=(2, 2),
                    bbox=(1, 1, 3, 3),
                    center=[0.5, 0.0, 1.0],
                )
            ],
            [
                GraphDetection(
                    label="desk",
                    object_id=1,
                    uv=(3, 3),
                    bbox=(2, 2, 5, 5),
                    center=[1.0, 0.2, 1.0],
                )
            ],
        ]
        for observation in iter_synthetic_observations(n_frames=2, detections=dets):
            builder.ingest_observation(observation)
        assert builder._index.has_frames() is True
        assert builder._index.snapshot()["stats"]["n_frames"] == 2
        rooms = enrich_rooms(builder._index)
        assert rooms["ran"] is True
        assert rooms["backend"] == "stream"
        assert "chair" in builder._index.labels()
    finally:
        builder.stop()


def test_snapshot_returns_copies() -> None:
    index = GraphIndex()
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[GraphDetection(label="cup", object_id=0, center=[1.0, 1.0, 1.0])],
        )
    )
    snapshot = index.snapshot()
    snapshot["objects"][0]["label"] = "mutated"
    snapshot["frames"][0]["objects"].append(99)
    assert index.describe(0)["label"] == "cup"
    assert index.frame_summary(0)["objects"] == [0]


def test_numpy_color_intrinsic_is_kept_when_depth_intrinsic_missing() -> None:
    index = GraphIndex()
    color = np.zeros((8, 8, 3), dtype=np.uint8)
    depth = np.full((8, 8), 1000, dtype=np.uint16)
    color_k = np.array(
        [[8.0, 0.0, 4.0, 0.0], [0.0, 8.0, 4.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    pose = pose_stamped_from_matrix(np.eye(4, dtype=np.float64), ts=1.0)
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=Image.from_numpy(color, format=ImageFormat.RGB, ts=1.0),
            pose=pose,
            sparse_depth=Image.from_numpy(depth, format=ImageFormat.DEPTH16, ts=1.0),
            color_intrinsic=color_k,
            detections=[GraphDetection(label="cup", uv=(4, 4))],
        )
    )
    center = index.describe(0)["center"]
    assert center is not None
    assert center[2] == pytest.approx(1.0, abs=0.05)
