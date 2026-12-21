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

from collections.abc import Iterator
from pathlib import Path

import numpy as np
import pytest

from dimos.agents.graph.index import GraphIndex
from dimos.agents.graph.live_graph import LiveGraphBuilder
from dimos.agents.graph.memory_store import load_memory, save_memory
from dimos.agents.graph.observation import GraphDetection, GraphObservation
from dimos.agents.graph.skills import GraphSkillContainer
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat


def _color(ts: float) -> Image:
    rgb = np.zeros((8, 8, 3), dtype=np.uint8)
    rgb[:, :] = (10, 20, 30)
    return Image.from_numpy(rgb, format=ImageFormat.RGB, ts=ts)


def _oven_observation(frame_id: int) -> GraphObservation:
    return GraphObservation(
        frame_id=frame_id,
        t=float(frame_id),
        color=_color(float(frame_id)),
        detections=[
            GraphDetection(
                label="oven",
                object_id=0,
                center=[1.0, 2.0, 0.5],
                bbox=(1, 1, 4, 4),
            )
        ],
    )


@pytest.fixture
def builder(tmp_path: Path) -> Iterator[LiveGraphBuilder]:
    module = LiveGraphBuilder(
        persist=True, memory_dir=str(tmp_path), segment=False, enrich=False
    )
    yield module
    module.stop()


@pytest.fixture
def restarted(tmp_path: Path) -> Iterator[LiveGraphBuilder]:
    module = LiveGraphBuilder(
        persist=True, memory_dir=str(tmp_path), segment=False, enrich=False
    )
    yield module
    module.stop()


@pytest.fixture
def skills(restarted: LiveGraphBuilder) -> Iterator[GraphSkillContainer]:
    module = GraphSkillContainer()
    module._graph = restarted
    yield module
    module.stop()


def test_persist_reload_keeps_search_and_jpeg(tmp_path: Path) -> None:
    index = GraphIndex()
    index.ingest_observation(_oven_observation(0))
    save_memory(index, tmp_path)

    restored = GraphIndex()
    assert load_memory(restored, tmp_path) is True
    hits = restored.search("oven")
    assert hits[0]["id"] == 0
    assert restored.look_frames(oid=0, k=1)[0]["image_b64"]
    assert restored.snapshot()["frames"][0]["object_regions"]["0"] == [1, 1, 4, 4]


def test_builder_reload_keeps_updating_and_skills_read_disk(
    builder: LiveGraphBuilder,
    restarted: LiveGraphBuilder,
    skills: GraphSkillContainer,
) -> None:
    builder.ingest_observation(_oven_observation(0))
    assert restarted.restore_memory() is True
    restarted.ingest_observation(_oven_observation(1))

    hits = skills.search("oven")
    assert '"id": 0' in hits
    described = skills.describe(0)
    assert "oven" in described
    snapshot = restarted.index_snapshot()
    assert '"frame_id": 1' in snapshot
