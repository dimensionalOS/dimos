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

import numpy as np
import pytest

from dimos.agents.graph.index import GraphIndex
from dimos.agents.graph.modules.skills import GraphSkillContainer
from dimos.agents.graph.observation import GraphDetection, GraphObservation
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat


class _StubGraph:
    def __init__(self, index: GraphIndex) -> None:
        self._index = index

    def index_snapshot(self) -> str:
        return self._index.snapshot_json()

    def frame_jpeg_b64(self, frame_id: int) -> str:
        return self._index.frame_jpeg_b64(frame_id)


@pytest.fixture
def skills() -> Iterator[GraphSkillContainer]:
    index = GraphIndex()
    rgb = np.zeros((6, 6, 3), dtype=np.uint8)
    index.ingest_observation(
        GraphObservation(
            frame_id=0,
            t=0.0,
            color=Image.from_numpy(rgb, format=ImageFormat.RGB, ts=0.0),
            detections=[GraphDetection(label="chair", object_id=4, center=[0.5, 0.0, 0.4])],
        )
    )
    module = GraphSkillContainer()
    module._graph = _StubGraph(index)
    yield module
    module.stop()


def test_search_skill_returns_json_hits(skills: GraphSkillContainer) -> None:
    hits = json.loads(skills.search("chair"))
    assert hits[0]["id"] == 4
    described = json.loads(skills.describe(4))
    assert described["label"] == "chair"


def test_look_frames_skill_returns_image_content(skills: GraphSkillContainer) -> None:
    result = skills.look_frames(id=4, k=1)
    encoded = result.agent_encode()
    assert result.metadata["frames"][0]["frame_id"] == 0
    assert "image_b64" not in json.dumps(result.to_json())
    assert any(
        item.get("type") == "image" and item.get("mimeType") == "image/jpeg" and item.get("data")
        for item in encoded
    )
