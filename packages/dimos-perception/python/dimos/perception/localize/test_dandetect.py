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

from __future__ import annotations

from collections.abc import Generator
import math
from typing import Any

import numpy as np
import pytest

from dimos.core.packages import MissingPackageError
from dimos.memory.store.memory import MemoryStore
from dimos.memory.type.embedding import Embedding
from dimos.memory.type.observation import Observation
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.perception.localize import dandetect
from dimos.perception.localize.dandetect import DanDetector, NoSegmenter, Option
from dimos.perception.localize.localize import IndexFrame, embed_index
from dimos.perception.localize.rig import Rig, RigCamera
from dimos.perception.localize.types import LocalizeParams
from dimos.protocol.tf.tf import MultiTBuffer

ROOM_PARAMS = LocalizeParams(candidate_floor=0.18, accept_score=0.32)


class _StubEmbedder:
    def embed(self, *images: Image) -> Embedding | list[Embedding]:
        vecs = [Embedding(np.array([1.0, 0.0], dtype=np.float32)) for _ in images]
        return vecs[0] if len(vecs) == 1 else vecs

    def embed_text(self, *texts: str) -> Embedding | list[Embedding]:
        vecs = [Embedding(np.array([1.0, 0.0], dtype=np.float32)) for _ in texts]
        return vecs[0] if len(vecs) == 1 else vecs

    def stop(self) -> None:
        pass


class _TwoViewScoreDetector:
    def __init__(self, scores: tuple[float, float]) -> None:
        self.scores = {1.0: scores[0], 2.0: scores[1]}

    def query_score_rows(
        self, image: Image, queries: list[str], threshold: float
    ) -> tuple[np.ndarray, np.ndarray]:
        score = self.scores[image.ts]
        if score < threshold:
            return np.empty((0, 4)), np.empty((0, len(queries)))
        boxes = np.array([[10.0, 10.0, 30.0, 30.0]], dtype=np.float32)
        rows = np.full((1, len(queries)), score, dtype=np.float32)
        return boxes, rows

    def stop(self) -> None:
        pass


@pytest.fixture
def two_view_rig() -> Generator[tuple[Rig, Any], None, None]:
    store = MemoryStore()
    color = store.stream("color_image", Image)
    depth = store.stream("depth_image", Image)
    tf = MultiTBuffer(buffer_size=math.inf)
    info = CameraInfo(
        frame_id="cam",
        height=40,
        width=40,
        K=[40.0, 0.0, 20.0, 0.0, 40.0, 20.0, 0.0, 0.0, 1.0],
    )

    for k, (ts, x_offset) in enumerate(((1.0, 0.0), (2.0, 0.02))):
        rgb = np.full((40, 40, 3), 120 + k, dtype=np.uint8)
        rgb[10:30, 10:30] = 220
        color.append(Image.from_numpy(rgb, format=ImageFormat.RGB, frame_id="cam", ts=ts), ts=ts)
        depth_mm = np.full((40, 40), 500, dtype=np.uint16)
        depth_mm[10:30, 10:30] = 450
        depth.append(
            Image.from_numpy(depth_mm, format=ImageFormat.DEPTH16, frame_id="cam", ts=ts), ts=ts
        )
        tf.receive_transform(
            Transform(
                translation=Vector3(x_offset, 0.0, 0.0),
                frame_id="world",
                child_frame_id="cam",
                ts=ts,
            )
        )

    rig = Rig(
        cameras={"cam": RigCamera(info=info, color=color, depth=depth)},
        tf=tf,
        world_frame="world",
    )
    index = embed_index(rig, _StubEmbedder(), 0.0, 3.0)  # type: ignore[arg-type]
    try:
        yield rig, index
    finally:
        store.stop()


@pytest.mark.parametrize(
    ("detector_name", "scores", "base", "fields", "expected_hits"),
    [
        # accept_score shift on non-default room params (floor 0.18, accept 0.32):
        # 0.25 fails owlv2 (0.32) but passes omdet's -0.10 shift (0.22).
        ("owlv2", (0.25, 0.25), ROOM_PARAMS, None, 0),
        ("omdet", (0.25, 0.25), ROOM_PARAMS, None, 1),
        # 0.40 passes owlv2 (0.32) but fails gdino's +0.15 shift (0.47).
        ("owlv2", (0.40, 0.40), ROOM_PARAMS, None, 1),
        ("gdino", (0.40, 0.40), ROOM_PARAMS, None, 0),
        ("gdino", (0.50, 0.50), ROOM_PARAMS, None, 1),
        # candidate_floor shift on non-default room params (floor 0.18, accept 0.32):
        # View 1 clears accept_score (0.60); view 2 is needed for min_views=2.
        # View 2 at 0.12 is dropped by owlv2 (0.18) but kept by omdet's -0.10 shift (0.08).
        ("owlv2", (0.60, 0.12), ROOM_PARAMS, None, 0),
        ("omdet", (0.60, 0.12), ROOM_PARAMS, None, 1),
        # View 2 at 0.22 is kept by owlv2 (0.18) but dropped by gdino's +0.10 shift (0.28).
        ("owlv2", (0.60, 0.22), ROOM_PARAMS, None, 1),
        ("gdino", (0.60, 0.22), ROOM_PARAMS, None, 0),
        # Per-call field overrides win over both accept_score and candidate_floor shifts.
        ("gdino", (0.40, 0.40), ROOM_PARAMS, {"accept_score": 0.38}, 1),
        ("gdino", (0.60, 0.22), ROOM_PARAMS, {"candidate_floor": 0.20}, 1),
        # Default desk params LocalizeParams() (floor 0.25, accept 0.40):
        # accept_score shifts:
        ("omdet", (0.32, 0.32), LocalizeParams(), None, 1),
        ("gdino", (0.50, 0.50), LocalizeParams(), None, 0),
        ("gdino", (0.56, 0.56), LocalizeParams(), None, 1),
        # candidate_floor shifts:
        ("owlv2", (0.60, 0.20), LocalizeParams(), None, 0),
        ("omdet", (0.60, 0.20), LocalizeParams(), None, 1),
        ("owlv2", (0.60, 0.30), LocalizeParams(), None, 1),
        ("gdino", (0.60, 0.30), LocalizeParams(), None, 0),
    ],
)
def test_shifted_detector_scales_gate_localization(
    monkeypatch: pytest.MonkeyPatch,
    two_view_rig: tuple[Rig, Any],
    detector_name: str,
    scores: tuple[float, float],
    base: LocalizeParams,
    fields: dict[str, Any] | None,
    expected_hits: int,
) -> None:
    rig, index = two_view_rig

    def fake_build(option: Option) -> Any:
        if option is dandetect.EMBEDDERS["siglip"]:
            return _StubEmbedder()
        if option is dandetect.SEGMENTERS["none"]:
            return NoSegmenter()
        return _TwoViewScoreDetector(scores)

    monkeypatch.setattr(dandetect, "_build", fake_build)

    with DanDetector(embedder="siglip", detector=detector_name, segmenter="none") as dan:
        (hits,) = dan.localize(
            ["box"], index=index, window=(0.0, 3.0), head=2.0, rig=rig, params=base, fields=fields
        )

    assert len(hits) == expected_hits


@pytest.mark.parametrize(
    ("option", "module", "what"),
    [
        pytest.param(
            dandetect.EMBEDDERS["siglip"],
            "dimos.models.embedding.siglip",
            "the model dimos.models.embedding.siglip:SigLIPModel",
            id="siglip",
        ),
        pytest.param(
            dandetect.DETECTORS["owlv2"],
            "dimos.perception.detection.detectors.owlv2",
            "the OWLv2 detector",
            id="owlv2",
        ),
    ],
)
def test_a_registered_model_names_the_package_to_install(
    option: Option, module: str, what: str, uninstall: Any
) -> None:
    uninstall("dimos-models", module)

    with pytest.raises(MissingPackageError) as error:
        dandetect._build(option)
    assert str(error.value) == f"{what} needs dimos-models: pip install dimos-models==1.2.3"


@pytest.mark.parametrize("lookup", ["frame", "depth", "backdrop"])
def test_rig_pairs_nearest_camera_sample(two_view_rig: tuple[Rig, Any], lookup: str) -> None:
    rig, _ = two_view_rig
    camera = rig.cameras["cam"]
    ts = 1.01
    color = Image.from_numpy(np.zeros((40, 40, 3), dtype=np.uint8), frame_id="cam", ts=ts)
    camera.color.append(color, ts=ts)
    if lookup == "frame":
        index = Observation(id=0, ts=ts, _data=IndexFrame(ts, "cam", 1.0))
        assert rig.frame_at(index).ts == ts
    elif lookup == "depth":
        depth = Image.from_numpy(
            np.ones((40, 40), dtype=np.uint16), format=ImageFormat.DEPTH16, ts=ts
        )
        camera.depth.append(depth, ts=ts)
        selected = rig.depth_at(ts, "cam")
        assert selected is not None and selected.ts == ts
    else:
        cloud = rig.backdrop(ts, "cam")
        assert cloud is not None
        _, colors = cloud.as_numpy()
        assert colors is not None and len(colors) and np.all(colors == 0)
