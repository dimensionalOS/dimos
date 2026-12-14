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

"""The SAM 3 host contract and its fake (no model, GPU or isolated env).

The runtime's own tests are in native/python/sam3/sam3_runtime/test_runtime.py.
"""

from collections.abc import Iterator
from typing import Any

import numpy as np
from numpy.typing import NDArray
from pydantic import ValidationError
import pytest

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.experimental.isolated_python.module import contract_rpc_names
from dimos.models.segmentation.fake_sam3 import FakeSam3Segmentation
from dimos.models.segmentation.prompted import PromptedSegmentationSpec, Segment
from dimos.models.segmentation.sam3 import Sam3Segmentation, Sam3SegmentationConfig
from dimos.protocol.encode.cbor import decode, encode
from dimos.protocol.rpc.spec import DEFAULT_RPC_TIMEOUTS
from dimos.spec.utils import spec_annotation_compliance, spec_methods_without_rpc

MAGENTA = (255, 0, 255)


def magenta_square() -> NDArray[np.uint8]:
    image = np.zeros((48, 64, 3), np.uint8)
    image[10:20, 30:50] = MAGENTA
    return image


@pytest.fixture
def fake() -> Iterator[FakeSam3Segmentation]:
    module = FakeSam3Segmentation(colors={"magenta": MAGENTA})
    try:
        yield module
    finally:
        module.stop()


def test_a_checkpoint_is_required() -> None:
    assert Sam3SegmentationConfig(model_path="facebook/sam3").model_path == "facebook/sam3"
    with pytest.raises(ValidationError):
        Sam3SegmentationConfig()  # type: ignore[call-arg]
    with pytest.raises(ValidationError):
        Sam3SegmentationConfig(model_path="")


def test_segment_and_model_load_get_long_timeouts() -> None:
    timeouts = Sam3SegmentationConfig(model_path="facebook/sam3").rpc_timeouts

    assert timeouts["segment"] >= 300.0
    assert timeouts["start"] == DEFAULT_RPC_TIMEOUTS["start"]  # the model loads in start
    assert timeouts["build"] == DEFAULT_RPC_TIMEOUTS["build"]  # the first env sync


def test_only_segment_is_forwarded_to_the_runtime() -> None:
    assert contract_rpc_names(Sam3Segmentation) == {"segment"}


@pytest.mark.parametrize("provider", [Sam3Segmentation, FakeSam3Segmentation])
def test_providers_satisfy_the_spec(provider: type[Module]) -> None:
    assert spec_annotation_compliance(provider, PromptedSegmentationSpec)
    assert spec_methods_without_rpc(provider, PromptedSegmentationSpec) == []


def test_segments_cross_the_wire() -> None:
    sent = [Segment(magenta_square()[..., 0] > 0, 0.9, (30.0, 10.0, 49.0, 19.0))]

    received = decode(encode(sent))

    assert isinstance(received[0], Segment)
    assert received[0].area == 200
    assert received[0].box == (30.0, 10.0, 49.0, 19.0)
    np.testing.assert_array_equal(received[0].mask, sent[0].mask)


def test_fake_finds_the_colour_a_prompt_names(fake: FakeSam3Segmentation) -> None:
    [found] = fake.segment(magenta_square(), "magenta block", threshold=0.4)

    assert found.area == 200
    assert found.box == (30.0, 10.0, 49.0, 19.0)
    assert found.score == 0.9
    assert fake.segment(magenta_square(), "white bowl") == []
    assert fake.segment(magenta_square(), "magenta block", threshold=0.95) == []


def test_fake_keeps_to_the_boxes(fake: FakeSam3Segmentation) -> None:
    [found] = fake.segment(magenta_square(), "magenta", boxes=[[0, 0, 39, 47]])

    assert found.area == 100
    assert fake.segment(magenta_square(), "magenta", boxes=[[0, 0, 5, 5]]) == []


class SegmentationUser(Module):
    _segmentation: PromptedSegmentationSpec

    @rpc
    def find(self, image: NDArray[np.uint8], text: str) -> list[dict[str, Any]]:
        found = self._segmentation.segment(image, text, boxes=[[0, 0, 63, 47]])
        return [{"area": s.area, "score": s.score, "box": s.box} for s in found]


def test_a_module_ref_segments_through_the_blueprint() -> None:
    coordinator = ModuleCoordinator.build(
        autoconnect(
            SegmentationUser.blueprint(),
            FakeSam3Segmentation.blueprint(colors={"magenta": MAGENTA}),
        ).solidify()
    )
    try:
        user = coordinator.get_instance(SegmentationUser)

        assert user.find(magenta_square(), "magenta block") == [
            {"area": 200, "score": 0.9, "box": (30.0, 10.0, 49.0, 19.0)}
        ]
    finally:
        coordinator.stop()
