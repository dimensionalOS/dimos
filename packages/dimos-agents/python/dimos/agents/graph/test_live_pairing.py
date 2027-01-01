# Copyright 2026-2027 Dimensional Inc.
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

from collections.abc import Iterator
import json
from pathlib import Path

import numpy as np
import pytest
from pytest_mock import MockerFixture

from dimos.agents.graph.memory_store import load_memory
from dimos.agents.graph.modules.live_graph import LiveGraphBuilder
from dimos.agents.graph.observation import (
    GraphDetection,
    GraphObservation,
    camera_info_from_intrinsic,
    pose_stamped_from_matrix,
)
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat

_K = np.array(
    [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]],
    dtype=np.float64,
)


class _BoxSegmenter:
    def detect(self, image: Image) -> list[GraphDetection]:
        del image
        return [GraphDetection(label="oven", kind="object", uv=(0, 0), bbox=(0, 0, 1, 1))]


def _color(ts: float) -> Image:
    rgb = np.zeros((4, 4, 3), dtype=np.uint8)
    rgb[:, :] = (10, 20, 30)
    return Image.from_numpy(rgb, format=ImageFormat.RGB, ts=ts)


def _depth(ts: float) -> Image:
    depth = np.full((4, 4), 1200, dtype=np.uint16)
    return Image.from_numpy(depth, format=ImageFormat.DEPTH16, ts=ts)


def _pose_at(x: float, ts: float):
    matrix = np.eye(4, dtype=np.float64)
    matrix[0, 3] = x
    return pose_stamped_from_matrix(matrix, ts)


def _project(builder: LiveGraphBuilder, ts: float, x: float = 0.0) -> None:
    builder._on_projection_pose(_pose_at(x, ts))


@pytest.fixture(autouse=True)
def _frozen_monotonic(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(
        "dimos.agents.graph.modules.live_graph.time.monotonic",
        lambda: 100.0,
    )


@pytest.fixture
def builder(tmp_path: Path) -> Iterator[LiveGraphBuilder]:
    module = LiveGraphBuilder(
        persist=True,
        memory_dir=str(tmp_path),
        segment=True,
        sparse_stride=1,
        enrich=False,
        pose_is_optical=True,
    )
    module.set_segmenter(_BoxSegmenter())
    yield module
    module.stop()


def test_queued_keyframe_keeps_the_pose_from_the_same_sample(
    builder: LiveGraphBuilder,
) -> None:
    info = camera_info_from_intrinsic(_K, width=4, height=4, ts=0.0)
    builder._on_odom(_pose_at(0.0, 1_700_000_000.0))
    builder._on_depth(_depth(1_700_000_000.0))
    _project(builder, 1_700_000_000.0)
    builder._on_color_camera_info(info)
    builder._on_depth_camera_info(info)
    builder._on_color(_color(1_700_000_000.0))
    builder._on_odom(_pose_at(5.0, 1_700_000_001.0))
    builder._on_depth(_depth(1_700_000_001.0))
    _project(builder, 1_700_000_001.0, 5.0)

    assert builder.process_pending() == 1
    first = builder._index.describe(0)
    assert first["label"] == "oven"
    assert first["center"][0] == pytest.approx(0.0, abs=0.2)
    assert builder._index.labels() == {"oven": 1}


def test_pose_pairs_with_color_when_lio_and_host_clocks_differ(
    builder: LiveGraphBuilder,
) -> None:
    info = camera_info_from_intrinsic(_K, width=4, height=4, ts=1_700_000_000.0)
    builder._on_odom(_pose_at(0.0, 12.0))
    builder._on_depth(_depth(1_700_000_000.0))
    _project(builder, 1_700_000_000.0)
    builder._on_color_camera_info(info)
    builder._on_depth_camera_info(info)
    builder._on_color(_color(1_700_000_000.0))
    assert builder.process_pending() == 1
    assert builder._index.has_frames() is True
    assert builder._index.describe(0)["center"][0] == pytest.approx(0.0, abs=0.2)
    assert builder._index.snapshot()["frames"][0]["t"] == pytest.approx(1_700_000_000.0)


def test_body_pose_uses_the_front_camera_optical_mount(tmp_path: Path) -> None:
    builder = LiveGraphBuilder(
        persist=False,
        memory_dir=str(tmp_path),
        segment=False,
        enrich=False,
        sparse_stride=1,
        pose_is_optical=False,
    )
    try:
        body = _pose_at(0.0, 1.0)
        optical = builder._optical_pose(body)
        assert optical.z == pytest.approx(0.03738, abs=1e-4)
        assert optical.x == pytest.approx(0.37646, abs=1e-4)
    finally:
        builder.stop()


def test_color_without_matching_depth_still_enters_the_graph(
    builder: LiveGraphBuilder,
) -> None:
    builder._on_odom(_pose_at(0.0, 1.0))
    builder._on_color(_color(1.0))
    builder._on_odom(_pose_at(0.1, 1.2))
    builder._on_depth(_depth(1.2))
    _project(builder, 1.2, 0.1)
    builder._on_color(_color(1.2))
    assert builder.process_pending() == 2
    frames = builder._index.snapshot()["frames"]
    assert frames[0]["t"] == pytest.approx(1.0)
    assert frames[1]["t"] == pytest.approx(1.2)
    assert builder._index.snapshot()["stats"]["n_frames"] == 2


def test_color_and_pose_ingest_when_depth_never_arrives(
    builder: LiveGraphBuilder,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr("dimos.agents.graph.modules.live_graph._DEPTH_WAIT_S", 0.0)
    builder._on_odom(_pose_at(0.0, 50.0))
    builder._on_color(_color(1.0))
    assert builder.process_pending() == 1
    assert builder._index.has_frames() is True
    assert builder._index.snapshot()["frames"][0]["t"] == pytest.approx(1.0)


def test_queue_drops_samples_older_than_two_seconds(builder: LiveGraphBuilder) -> None:
    builder._on_color(_color(1.0))
    builder._on_odom(_pose_at(0.0, 1.0))
    builder._on_depth(_depth(1.0))
    _project(builder, 1.0)
    builder._on_color(_color(4.0))
    builder._on_odom(_pose_at(0.2, 4.0))
    builder._on_depth(_depth(4.0))
    _project(builder, 4.0, 0.2)
    assert builder.process_pending() == 1
    assert builder._index.snapshot()["frames"][0]["t"] == pytest.approx(4.0)


def test_stop_rejects_later_ingest(builder: LiveGraphBuilder) -> None:
    builder._stop.set()
    builder.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[],
        )
    )
    assert builder.process_pending() == 0
    assert builder._index.has_frames() is False


def test_stop_during_detection_does_not_mutate_the_index(
    builder: LiveGraphBuilder,
    mocker: MockerFixture,
) -> None:
    def _detect_then_stop(
        image: Image | None,
        detections: list[GraphDetection],
        segmenter: object,
    ) -> list[GraphDetection]:
        del image, detections, segmenter
        builder._stop.set()
        return [GraphDetection(label="oven", kind="object", uv=(0, 0), bbox=(0, 0, 1, 1))]

    mocker.patch(
        "dimos.agents.graph.modules.live_graph.complete_detections",
        side_effect=_detect_then_stop,
    )
    builder.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[],
        )
    )
    assert builder._index.has_frames() is False


def test_reload_skips_replayed_timestamps(builder: LiveGraphBuilder, tmp_path: Path) -> None:
    info = camera_info_from_intrinsic(_K, width=4, height=4, ts=0.0)
    builder._on_odom(_pose_at(0.0, 1_700_000_000.0))
    builder._on_depth(_depth(1_700_000_000.0))
    _project(builder, 1_700_000_000.0)
    builder._on_color_camera_info(info)
    builder._on_depth_camera_info(info)
    builder._on_color(_color(1_700_000_000.0))
    assert builder.process_pending() == 1

    restarted = LiveGraphBuilder(
        persist=True,
        memory_dir=str(tmp_path),
        segment=True,
        sparse_stride=1,
        enrich=False,
        pose_is_optical=True,
    )
    restarted.set_segmenter(_BoxSegmenter())
    try:
        assert restarted.restore_memory() is True
        restarted._on_odom(_pose_at(0.0, 1_700_000_000.0))
        restarted._on_depth(_depth(1_700_000_000.0))
        _project(restarted, 1_700_000_000.0)
        restarted._on_color_camera_info(info)
        restarted._on_depth_camera_info(info)
        restarted._on_color(_color(1_700_000_000.0))
        restarted.process_pending()
        snapshot = restarted._index.snapshot()
    finally:
        restarted.stop()

    assert snapshot["stats"]["n_frames"] == 1
    assert snapshot["stats"]["n_objects"] == 1
    assert snapshot["objects"][0]["label"] == "oven"


def test_enrich_during_ingest_leaves_new_frames_unenriched(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    builder = LiveGraphBuilder(
        persist=False,
        memory_dir=str(tmp_path),
        segment=False,
        enrich=True,
        enrich_captions=False,
    )

    def _enrich(index: object, **kwargs: object) -> dict[str, object]:
        del kwargs
        builder.ingest_observation(
            GraphObservation(
                frame_id=1,
                t=2.0,
                color=_color(2.0),
                detections=[GraphDetection(label="cup", object_id=1, center=[0.0, 0.0, 1.0])],
            )
        )
        return {"rooms": {"ran": True, "n_objects": 1}}

    monkeypatch.setattr("dimos.agents.graph.modules.live_graph.enrich_index", _enrich)
    try:
        builder.ingest_observation(
            GraphObservation(
                frame_id=0,
                t=1.0,
                color=_color(1.0),
                detections=[GraphDetection(label="oven", object_id=0, center=[1.0, 0.0, 1.0])],
            )
        )
        builder.enrich_memory()
        assert builder._enriched is False
        assert builder._index.snapshot()["stats"]["n_frames"] == 2
    finally:
        builder.stop()


def test_depth_requires_the_exact_color_timestamp(
    builder: LiveGraphBuilder,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    leftover = np.full((4, 4), 1000, dtype=np.uint16)
    current = np.full((4, 4), 2000, dtype=np.uint16)
    monkeypatch.setattr(
        "dimos.agents.graph.modules.live_graph.time.monotonic",
        lambda: 100.0,
    )
    builder._on_odom(_pose_at(0.0, 1.033))
    builder._on_depth(Image.from_numpy(leftover, format=ImageFormat.DEPTH16, ts=1.000))
    builder._on_color(_color(1.033))
    builder._on_color_camera_info(camera_info_from_intrinsic(_K, width=4, height=4, ts=1.033))
    builder._on_depth_camera_info(camera_info_from_intrinsic(_K, width=4, height=4, ts=1.033))
    assert builder.process_pending() == 0
    builder._on_depth(Image.from_numpy(current, format=ImageFormat.DEPTH16, ts=1.033))
    _project(builder, 1.033)
    assert builder.process_pending() == 1
    assert builder._index.describe(0)["center"][2] == pytest.approx(2.0, abs=0.05)


def test_depth_pairs_to_the_color_timestamp_not_the_pose(
    builder: LiveGraphBuilder,
) -> None:
    near = np.full((4, 4), 1000, dtype=np.uint16)
    far = np.full((4, 4), 2000, dtype=np.uint16)
    builder._on_color(_color(1.000))
    builder._on_odom(_pose_at(0.0, 1.040))
    builder._on_depth(Image.from_numpy(near, format=ImageFormat.DEPTH16, ts=1.000))
    _project(builder, 1.000)
    builder._on_depth(Image.from_numpy(far, format=ImageFormat.DEPTH16, ts=1.067))
    builder._on_color_camera_info(camera_info_from_intrinsic(_K, width=4, height=4, ts=1.000))
    builder._on_depth_camera_info(camera_info_from_intrinsic(_K, width=4, height=4, ts=1.000))
    assert builder.process_pending() == 1
    assert builder._index.describe(0)["center"][2] == pytest.approx(1.0, abs=0.05)


def test_enrich_runs_while_live_frames_keep_arriving(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    builder = LiveGraphBuilder(
        persist=False,
        memory_dir=str(tmp_path),
        segment=False,
        enrich=True,
        enrich_captions=False,
    )
    monkeypatch.setattr("dimos.agents.graph.modules.live_graph._ENRICH_INTERVAL_S", 0.0)
    try:
        builder.ingest_observation(
            GraphObservation(
                frame_id=0,
                t=1.0,
                color=_color(1.0),
                detections=[GraphDetection(label="oven", object_id=0, center=[1.0, 0.0, 1.0])],
            )
        )
        builder._enrich_if_idle()
        assert builder._index.describe(0)["room"]["name"] == "room_0"
        builder.ingest_observation(
            GraphObservation(
                frame_id=1,
                t=1.1,
                color=_color(1.1),
                detections=[GraphDetection(label="bowl", object_id=1, center=[8.0, 0.0, 1.0])],
            )
        )
        assert builder._enriched is False
        builder._enrich_if_idle()
        assert builder._index.describe(1)["room"]["name"] == "room_1"
    finally:
        builder.stop()


def test_enrich_finishes_when_captions_are_disabled(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    builder = LiveGraphBuilder(
        persist=False,
        memory_dir=str(tmp_path),
        segment=False,
        enrich=True,
        enrich_captions=False,
    )
    monkeypatch.setattr("dimos.agents.graph.modules.live_graph._ENRICH_INTERVAL_S", 0.0)
    try:
        builder.ingest_observation(
            GraphObservation(
                frame_id=0,
                t=1.0,
                color=_color(1.0),
                detections=[
                    GraphDetection(
                        label="cup",
                        object_id=0,
                        center=[1.0, 0.0, 1.0],
                        box=[[0.9, -0.1, 0.9], [1.1, 0.1, 1.1]],
                    )
                ],
            )
        )
        builder._enrich_if_idle()
        assert builder._enriched is True
        builder._enrich_if_idle()
        assert builder._enriched is True
        assert builder._index.needs_enrichment(captions=False) is False
    finally:
        builder.stop()


def test_watchdog_captions_without_rewriting_rooms(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    builder = LiveGraphBuilder(
        persist=False,
        memory_dir=str(tmp_path),
        segment=False,
        enrich=True,
        enrich_captions=True,
    )
    monkeypatch.setattr("dimos.agents.graph.modules.live_graph._ENRICH_INTERVAL_S", 0.0)
    calls: list[dict[str, object]] = []

    def _enrich(index: object, **kwargs: object) -> dict[str, object]:
        calls.append(dict(kwargs))
        graph = index
        assert isinstance(graph, type(builder._index))
        if kwargs.get("rooms"):
            graph.apply_rooms({0: {"id": 0, "name": "room_0"}})
        if kwargs.get("relations"):
            graph.apply_relations([])
        if kwargs.get("captions"):
            return {
                "rooms": {"ran": bool(kwargs.get("rooms")), "n_objects": 1},
                "relations": {"ran": bool(kwargs.get("relations")), "n_edges": 0},
                "captions": {"ran": True, "n_captions": 0},
            }
        return {"rooms": {"ran": True, "n_objects": 1}}

    monkeypatch.setattr("dimos.agents.graph.modules.live_graph.enrich_index", _enrich)
    try:
        builder.ingest_observation(
            GraphObservation(
                frame_id=0,
                t=1.0,
                color=_color(1.0),
                detections=[GraphDetection(label="oven", object_id=0, center=[1.0, 0.0, 1.0])],
            )
        )
        builder._enrich_if_idle()
        builder._enrich_if_idle()
        assert calls[0]["rooms"] is True
        assert calls[0]["relations"] is True
        assert calls[1]["rooms"] is False
        assert calls[1]["relations"] is False
        assert calls[1]["captions"] is True
        assert builder._index.frame_summary(0)["caption"] is None
    finally:
        builder.stop()


def test_enrich_finishes_when_the_caption_key_is_missing(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    builder = LiveGraphBuilder(
        persist=False,
        memory_dir=str(tmp_path),
        segment=False,
        enrich=True,
        enrich_captions=True,
    )
    monkeypatch.setattr("dimos.agents.graph.captions.openai_api_key", lambda: None)
    monkeypatch.setattr("dimos.agents.graph.modules.live_graph._ENRICH_INTERVAL_S", 0.0)
    try:
        builder.ingest_observation(
            GraphObservation(
                frame_id=0,
                t=1.0,
                color=_color(1.0),
                detections=[GraphDetection(label="oven", object_id=0, center=[1.0, 0.0, 1.0])],
            )
        )
        builder._enrich_if_idle()
        assert builder._enriched is True
        assert builder._index.frame_summary(0)["caption"] is None
    finally:
        builder.stop()


def test_stalled_odometry_holds_the_latest_pose(builder: LiveGraphBuilder) -> None:
    info = camera_info_from_intrinsic(_K, width=4, height=4, ts=0.0)
    builder._on_odom(_pose_at(0.0, 1.0))
    builder._on_odom(_pose_at(1.0, 1.1))
    builder._on_color_camera_info(info)
    builder._on_depth_camera_info(info)
    builder._on_depth(_depth(2.0))
    _project(builder, 2.0, 1.0)
    builder._on_color(_color(2.0))
    assert builder.process_pending() == 1
    builder._on_depth(_depth(2.1))
    _project(builder, 2.1, 1.0)
    builder._on_color(_color(2.1))
    assert builder.process_pending() == 1
    frames = builder._index.snapshot()["frames"]
    assert frames[0]["pose"][0] == pytest.approx(1.0, abs=0.05)
    assert frames[1]["pose"][0] == pytest.approx(1.0, abs=0.05)


def test_delayed_pose_more_than_one_second_old_does_not_bind_the_next_color(
    builder: LiveGraphBuilder,
) -> None:
    info = camera_info_from_intrinsic(_K, width=4, height=4, ts=0.0)
    builder._on_slam_odom(
        Odometry(ts=3.0, frame_id="map", child_frame_id="body", pose=Pose(2.0, 0.0, 0.0))
    )
    builder._on_odom(_pose_at(0.0, 1.5))
    builder._on_depth(_depth(3.0))
    _project(builder, 3.0, 2.0)
    builder._on_color_camera_info(info)
    builder._on_depth_camera_info(info)
    builder._on_color(_color(3.0))
    assert builder.process_pending() == 1
    assert builder._index.snapshot()["frames"][0]["pose"][0] == pytest.approx(2.0, abs=0.05)


def test_delayed_odom_does_not_replace_a_newer_slam_pose(
    builder: LiveGraphBuilder,
) -> None:
    info = camera_info_from_intrinsic(_K, width=4, height=4, ts=0.0)
    builder._on_slam_odom(
        Odometry(ts=2.0, frame_id="map", child_frame_id="body", pose=Pose(2.0, 0.0, 0.0))
    )
    builder._on_odom(_pose_at(0.0, 1.0))
    builder._on_depth(_depth(2.0))
    _project(builder, 2.0, 2.0)
    builder._on_color_camera_info(info)
    builder._on_depth_camera_info(info)
    builder._on_color(_color(2.0))
    assert builder.process_pending() == 1
    assert builder._index.snapshot()["frames"][0]["pose"][0] == pytest.approx(2.0, abs=0.05)


def test_projection_pose_wins_over_a_later_odom_update(
    builder: LiveGraphBuilder,
) -> None:
    info = camera_info_from_intrinsic(_K, width=4, height=4, ts=0.0)
    builder._on_odom(_pose_at(5.0, 1.1))
    builder._on_depth(_depth(1.0))
    builder._on_color_camera_info(info)
    builder._on_depth_camera_info(info)
    builder._on_color(_color(1.0))
    assert builder.process_pending() == 0
    builder._on_projection_pose(_pose_at(0.0, 1.0))
    assert builder.process_pending() == 1
    assert builder._index.describe(0)["center"][0] == pytest.approx(0.0, abs=0.2)
    assert builder._index.snapshot()["frames"][0]["pose"][0] == pytest.approx(0.0, abs=0.05)


def test_newer_projection_pose_does_not_pair_depth_with_odom(
    builder: LiveGraphBuilder,
) -> None:
    info = camera_info_from_intrinsic(_K, width=4, height=4, ts=0.0)
    builder._on_odom(_pose_at(5.0, 1.0))
    builder._on_depth(_depth(1.0))
    builder._on_color_camera_info(info)
    builder._on_depth_camera_info(info)
    builder._on_color(_color(1.0))
    builder._on_projection_pose(_pose_at(2.0, 1.1))
    assert builder.process_pending() == 1
    assert builder._index.has_frames() is True
    assert builder._index.snapshot()["frames"][0]["pose"][0] == pytest.approx(5.0, abs=0.05)
    assert builder._index.describe(0).get("center") in (None, [])


def test_depth_frame_drops_when_projection_pose_times_out(
    builder: LiveGraphBuilder,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    info = camera_info_from_intrinsic(_K, width=4, height=4, ts=0.0)
    monkeypatch.setattr("dimos.agents.graph.modules.live_graph._DEPTH_WAIT_S", 0.0)
    builder._on_odom(_pose_at(5.0, 1.0))
    builder._on_depth(_depth(1.0))
    builder._on_color_camera_info(info)
    builder._on_depth_camera_info(info)
    builder._on_color(_color(1.0))
    assert builder.process_pending() == 1
    assert builder._index.has_frames() is True
    assert builder._index.snapshot()["frames"][0]["pose"][0] == pytest.approx(5.0, abs=0.05)
    assert builder._index.describe(0).get("center") in (None, [])


def test_startup_color_waits_for_a_pose_inside_the_pairing_window(
    builder: LiveGraphBuilder,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    clock = {"now": 100.0}
    monkeypatch.setattr(
        "dimos.agents.graph.modules.live_graph.time.monotonic",
        lambda: clock["now"],
    )
    builder._on_color(_color(1.0))
    clock["now"] = 100.75
    assert builder.process_pending() == 0
    assert len(builder._colors) == 1
    builder._on_odom(_pose_at(0.0, 1.0))
    assert builder.process_pending() == 1
    assert builder._index.snapshot()["frames"][0]["t"] == pytest.approx(1.0)


def test_late_first_odometry_does_not_place_an_earlier_color(
    builder: LiveGraphBuilder,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    clock = {"now": 100.0}
    monkeypatch.setattr(
        "dimos.agents.graph.modules.live_graph.time.monotonic",
        lambda: clock["now"],
    )
    builder._on_color(_color(1.0))
    clock["now"] = 101.1
    builder._on_odom(_pose_at(2.0, 1.1))
    assert builder.process_pending() == 0
    assert len(builder._colors) == 1
    assert builder._index.has_frames() is False


def test_second_queued_color_reuses_a_pose_inside_the_receive_window(
    builder: LiveGraphBuilder,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    clock = {"now": 100.0}
    monkeypatch.setattr(
        "dimos.agents.graph.modules.live_graph.time.monotonic",
        lambda: clock["now"],
    )
    builder._on_color(_color(1.0))
    clock["now"] = 100.2
    builder._on_color(_color(1.2))
    clock["now"] = 100.3
    builder._on_odom(_pose_at(1.0, 1.3))
    clock["now"] = 100.8
    assert builder.process_pending() == 2
    frames = builder._index.snapshot()["frames"]
    assert [frame["t"] for frame in frames] == [pytest.approx(1.0), pytest.approx(1.2)]
    assert frames[0]["pose"][0] == pytest.approx(1.0, abs=0.05)
    assert frames[1]["pose"][0] == pytest.approx(1.0, abs=0.05)


def test_unmatched_startup_color_does_not_block_a_later_posed_frame(
    builder: LiveGraphBuilder,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    clock = {"now": 100.0}
    monkeypatch.setattr(
        "dimos.agents.graph.modules.live_graph.time.monotonic",
        lambda: clock["now"],
    )
    builder._on_color(_color(0.0))
    clock["now"] = 100.8
    builder._on_color(_color(0.8))
    clock["now"] = 101.1
    builder._on_odom(_pose_at(1.0, 1.1))
    clock["now"] = 101.3
    assert builder.process_pending() == 1
    frames = builder._index.snapshot()["frames"]
    assert [frame["t"] for frame in frames] == [pytest.approx(0.8)]
    assert len(builder._colors) == 1
    clock["now"] = 102.0
    assert builder.process_pending() == 0
    assert len(builder._colors) == 0


def test_startup_depth_pair_waits_for_its_projection_pose(
    builder: LiveGraphBuilder,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    clock = {"now": 100.0}
    monkeypatch.setattr(
        "dimos.agents.graph.modules.live_graph.time.monotonic",
        lambda: clock["now"],
    )
    info = camera_info_from_intrinsic(_K, width=4, height=4, ts=0.0)
    builder._on_color_camera_info(info)
    builder._on_depth_camera_info(info)
    builder._on_depth(_depth(0.0))
    builder._on_color(_color(0.0))
    clock["now"] = 100.8
    builder._on_color(_color(0.8))
    clock["now"] = 101.1
    builder._on_odom(_pose_at(1.0, 1.1))
    assert builder.process_pending() == 0
    assert len(builder._colors) == 2
    clock["now"] = 101.2
    builder._on_projection_pose(_pose_at(0.0, 0.0))
    assert builder.process_pending() == 1
    clock["now"] = 101.3
    assert builder.process_pending() == 1
    times = sorted(frame["t"] for frame in builder._index.snapshot()["frames"])
    assert times == [pytest.approx(0.0), pytest.approx(0.8)]
    assert len(builder._colors) == 0


def test_projection_pose_after_one_second_still_binds_the_color(
    builder: LiveGraphBuilder,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    clock = {"now": 100.0}
    monkeypatch.setattr(
        "dimos.agents.graph.modules.live_graph.time.monotonic",
        lambda: clock["now"],
    )
    builder._on_color(_color(1.0))
    builder._on_depth(_depth(1.0))
    clock["now"] = 101.1
    assert builder.process_pending() == 0
    assert len(builder._colors) == 1
    builder._on_projection_pose(_pose_at(0.0, 1.0))
    assert builder.process_pending() == 1
    assert builder._index.snapshot()["frames"][0]["t"] == pytest.approx(1.0)


def test_later_projection_pose_keeps_a_queued_color_until_its_pose_arrives(
    builder: LiveGraphBuilder,
) -> None:
    info = camera_info_from_intrinsic(_K, width=4, height=4, ts=0.0)
    builder._on_depth(_depth(1.0))
    builder._on_color_camera_info(info)
    builder._on_depth_camera_info(info)
    builder._on_color(_color(1.0))
    builder._on_projection_pose(_pose_at(2.0, 2.0))
    assert builder.process_pending() == 0
    assert builder._index.has_frames() is False
    assert len(builder._colors) == 1
    builder._on_odom(_pose_at(0.0, 1.0))
    assert builder.process_pending() == 1
    assert builder._index.snapshot()["frames"][0]["t"] == pytest.approx(1.0)
    assert builder._index.describe(0).get("center") in (None, [])


def test_duplicate_delayed_odom_does_not_reset_the_pose_clock(
    builder: LiveGraphBuilder,
) -> None:
    builder._on_slam_odom(
        Odometry(ts=12.1, frame_id="map", child_frame_id="body", pose=Pose(1.0, 0.0, 0.0))
    )
    builder._on_slam_odom(
        Odometry(ts=12.0, frame_id="map", child_frame_id="body", pose=Pose(0.2, 0.0, 0.0))
    )
    builder._on_odom(_pose_at(0.2, 12.0))
    assert builder._latest_pose is not None
    assert builder._latest_pose.ts == pytest.approx(12.1)
    assert builder._latest_pose.x == pytest.approx(1.0, abs=0.05)


def test_slam_clock_reset_from_three_seconds_is_accepted(
    builder: LiveGraphBuilder,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr("dimos.agents.graph.modules.live_graph._DEPTH_WAIT_S", 0.0)
    info = camera_info_from_intrinsic(_K, width=4, height=4, ts=0.0)
    builder._on_slam_odom(
        Odometry(ts=3.0, frame_id="map", child_frame_id="body", pose=Pose(2.0, 0.0, 0.0))
    )
    builder._on_slam_odom(
        Odometry(ts=0.0, frame_id="map", child_frame_id="body", pose=Pose(0.4, 0.0, 0.0))
    )
    builder._on_slam_odom(
        Odometry(ts=0.1, frame_id="map", child_frame_id="body", pose=Pose(0.5, 0.0, 0.0))
    )
    builder._on_color_camera_info(info)
    builder._on_depth_camera_info(info)
    builder._on_color(_color(0.2))
    assert builder.process_pending() == 1
    assert builder._index.snapshot()["frames"][0]["pose"][0] == pytest.approx(0.5, abs=0.05)


def test_incomplete_frame_does_not_block_a_later_complete_frame(
    builder: LiveGraphBuilder,
) -> None:
    info = camera_info_from_intrinsic(_K, width=4, height=4, ts=0.0)
    builder._on_color_camera_info(info)
    builder._on_depth_camera_info(info)
    builder._on_depth(_depth(1.0))
    builder._on_color(_color(1.0))
    builder._on_projection_pose(_pose_at(2.0, 2.0))
    builder._on_depth(_depth(2.0))
    builder._on_color(_color(2.0))
    assert builder.process_pending() == 1
    assert builder._index.snapshot()["frames"][0]["t"] == pytest.approx(2.0)
    assert builder._index.snapshot()["frames"][0]["pose"][0] == pytest.approx(2.0, abs=0.05)


def test_restarted_pose_clock_replaces_a_future_sample(
    builder: LiveGraphBuilder,
) -> None:
    info = camera_info_from_intrinsic(_K, width=4, height=4, ts=0.0)
    builder._on_slam_odom(
        Odometry(ts=100.0, frame_id="map", child_frame_id="body", pose=Pose(4.0, 0.0, 0.0))
    )
    builder._on_odom(_pose_at(1.0, 1.0))
    builder._on_depth(_depth(2.0))
    _project(builder, 2.0, 1.0)
    builder._on_color_camera_info(info)
    builder._on_depth_camera_info(info)
    builder._on_color(_color(2.0))
    assert builder.process_pending() == 1
    assert builder._index.snapshot()["frames"][0]["pose"][0] == pytest.approx(1.0, abs=0.05)


def test_shutdown_still_runs_pending_captions(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    builder = LiveGraphBuilder(
        persist=False,
        memory_dir=str(tmp_path),
        segment=False,
        enrich=True,
        enrich_captions=True,
    )
    seen: dict[str, object] = {}

    def _enrich(index: object, **kwargs: object) -> dict[str, object]:
        del index
        seen.update(kwargs)
        return {
            "rooms": {"ran": True, "n_objects": 0},
            "relations": {"ran": True, "n_edges": 0},
            "captions": {"ran": True, "n_captions": 1},
        }

    monkeypatch.setattr("dimos.agents.graph.modules.live_graph.enrich_index", _enrich)
    try:
        builder.ingest_observation(
            GraphObservation(
                frame_id=0,
                t=1.0,
                color=_color(1.0),
                detections=[GraphDetection(label="oven", object_id=0, center=[1.0, 0.0, 1.0])],
            )
        )
        builder.stop()
        assert seen["captions"] is True
        assert callable(seen["should_stop"])
        assert seen["max_captions"] == 4
    finally:
        builder.stop()


def test_shutdown_reports_a_missing_caption_key(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    builder = LiveGraphBuilder(
        persist=False,
        memory_dir=str(tmp_path),
        segment=False,
        enrich=True,
        enrich_captions=True,
    )
    monkeypatch.setattr("dimos.agents.graph.captions.openai_api_key", lambda: None)
    monkeypatch.setattr("dimos.agents.graph.modules.live_graph.openai_api_key", lambda: None)
    try:
        builder.ingest_observation(
            GraphObservation(
                frame_id=0,
                t=1.0,
                color=_color(1.0),
                detections=[GraphDetection(label="oven", object_id=0, center=[1.0, 0.0, 1.0])],
            )
        )
        builder.stop()
        summary = json.loads(builder.enrich_status() or "{}")
        assert summary["captions"]["reason"] == "missing_openai_api_key"
        assert builder._index.frame_summary(0)["caption"] is None
    finally:
        builder.stop()


def test_shutdown_saves_when_caption_key_lookup_fails(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    builder = LiveGraphBuilder(
        persist=True,
        memory_dir=str(tmp_path),
        segment=False,
        enrich=True,
        enrich_captions=True,
    )
    lookups = {"n": 0}

    def _raise_key() -> str | None:
        lookups["n"] += 1
        raise UnicodeDecodeError("utf-8", b"\xff", 0, 1, "invalid")

    monkeypatch.setattr("dimos.agents.graph.modules.live_graph.openai_api_key", _raise_key)
    monkeypatch.setattr("dimos.agents.graph.captions.openai_api_key", lambda: None)
    try:
        builder.ingest_observation(
            GraphObservation(
                frame_id=0,
                t=1.0,
                color=_color(1.0),
                detections=[GraphDetection(label="oven", object_id=0, center=[1.0, 0.0, 1.0])],
            )
        )
        (tmp_path / "retrieval_index.json").unlink()
        builder.stop()
        assert lookups["n"] >= 1
        restored = builder._index.__class__()
        assert load_memory(restored, tmp_path) is True
        assert restored.snapshot()["stats"]["n_frames"] == 1
        assert restored.search("oven")
    finally:
        builder.stop()


def test_persist_after_stop_does_not_overwrite_a_newer_bank(tmp_path: Path) -> None:
    builder = LiveGraphBuilder(
        persist=True,
        memory_dir=str(tmp_path),
        segment=False,
        enrich=False,
    )
    builder.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[GraphDetection(label="oven", object_id=0, center=[1.0, 0.0, 1.0])],
        )
    )
    builder.stop()
    newer = LiveGraphBuilder(
        persist=True,
        memory_dir=str(tmp_path),
        segment=False,
        enrich=False,
    )
    try:
        assert newer.restore_memory() is True
        newer.ingest_observation(
            GraphObservation(
                frame_id=1,
                t=2.0,
                color=_color(2.0),
                detections=[GraphDetection(label="bowl", object_id=1, center=[0.0, 1.0, 1.0])],
            )
        )
        builder._index.ingest_observation(
            GraphObservation(
                frame_id=2,
                t=3.0,
                color=_color(3.0),
                detections=[GraphDetection(label="cup", object_id=2, center=[2.0, 0.0, 1.0])],
            )
        )
        assert builder._persist() is None
        builder.stop()
    finally:
        newer.stop()
    restored = builder._index.__class__()
    assert load_memory(restored, tmp_path) is True
    assert restored.snapshot()["stats"]["n_frames"] == 2
    assert restored.search("bowl")
    assert restored.search("cup") == []


def test_rpc_ingest_advances_the_live_frame_id(builder: LiveGraphBuilder) -> None:
    info = camera_info_from_intrinsic(_K, width=4, height=4, ts=0.0)
    builder.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=1.0,
            color=_color(1.0),
            detections=[GraphDetection(label="oven", object_id=0, center=[1.0, 0.0, 1.0])],
        )
    )
    builder._on_odom(_pose_at(0.0, 2.0))
    builder._on_depth(_depth(2.0))
    _project(builder, 2.0)
    builder._on_color_camera_info(info)
    builder._on_depth_camera_info(info)
    builder._on_color(_color(2.0))
    assert builder.process_pending() == 1
    snapshot = builder._index.snapshot()
    assert snapshot["stats"]["n_frames"] == 2
    assert {frame["frame_id"] for frame in snapshot["frames"]} == {0, 1}
    assert builder._index.frame_summary(0)["objects"] == [0]
