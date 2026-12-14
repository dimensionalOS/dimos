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

"""Runtime behaviour with the model mocked: no GPU, checkpoint or transformers needed."""

from __future__ import annotations

from collections.abc import Iterator
import inspect
from typing import Any

import numpy as np
import pytest
from pytest_mock import MockerFixture
import sam3_runtime.runtime as runtime_module
from sam3_runtime.runtime import Sam3SegmentationRuntime

from dimos.experimental.isolated_python.bootstrap import validate_runtime
from dimos.models.segmentation.prompted import Segment
from dimos.models.segmentation.sam3 import Sam3Error, Sam3Segmentation, Sam3SegmentationConfig

IMAGE = np.zeros((48, 64, 3), np.uint8)


def segment(score: float) -> Segment:
    mask = np.zeros((48, 64), bool)
    mask[10:20, 30:50] = True
    return Segment(mask, score, (30.0, 10.0, 49.0, 19.0))


@pytest.fixture
def backend(mocker: MockerFixture) -> Any:
    create = mocker.patch.object(runtime_module, "_create_backend")
    create.return_value.device = "cpu"
    create.return_value.segment.return_value = [segment(0.5), segment(0.9)]
    return create


@pytest.fixture
def module(backend: Any) -> Iterator[Sam3SegmentationRuntime]:
    instance = runtime(model_path="/models/sam3")
    try:
        yield instance
    finally:
        instance.stop()


def runtime(**config: Any) -> Sam3SegmentationRuntime:
    values = Sam3SegmentationConfig(**config).model_dump(exclude={"rpc_transport", "g"})
    return Sam3SegmentationRuntime(_isolated_python_runtime=True, **values)


def test_runtime_implements_the_host_contract() -> None:
    validate_runtime(Sam3Segmentation, Sam3SegmentationRuntime)
    assert inspect.signature(Sam3Segmentation.segment) == inspect.signature(
        Sam3SegmentationRuntime.segment
    )


def test_start_loads_the_model_once(module: Sam3SegmentationRuntime, backend: Any) -> None:
    module.start()
    module.start()

    backend.assert_called_once_with(module.config)
    assert module.config.model_path == "/models/sam3"


def test_load_failure_is_explicit(module: Sam3SegmentationRuntime, backend: Any) -> None:
    backend.side_effect = OSError("no such checkpoint")

    with pytest.raises(Sam3Error, match="failed to load SAM 3.*no such checkpoint"):
        module.start()


def test_segment_before_start_fails(module: Sam3SegmentationRuntime) -> None:
    with pytest.raises(Sam3Error, match="not been started"):
        module.segment(IMAGE, "cup")


def test_segments_come_back_best_first(module: Sam3SegmentationRuntime) -> None:
    module.start()

    segments = module.segment(IMAGE, "cup")

    assert [s.score for s in segments] == [0.9, 0.5]
    assert segments[0].mask.shape == (48, 64)
    assert segments[0].area == 200


def test_thresholds_default_to_the_config(backend: Any) -> None:
    module = runtime(model_path="/models/sam3", threshold=0.25, mask_threshold=0.6)
    try:
        module.start()
        module.segment(IMAGE, "cup")
        module.segment(IMAGE, "cup", threshold=0.7, mask_threshold=0.3)
    finally:
        module.stop()

    calls = backend.return_value.segment.call_args_list
    assert calls[0].args[1:] == ("cup", None, 0.25, 0.6)
    assert calls[1].args[1:] == ("cup", None, 0.7, 0.3)


def test_boxes_and_image_reach_the_model_normalized(
    module: Sam3SegmentationRuntime, backend: Any
) -> None:
    module.start()

    module.segment(IMAGE.astype(np.float32), boxes=[[1, 2, 3, 4]])

    image, text, boxes = backend.return_value.segment.call_args.args[:3]
    assert image.dtype == np.uint8 and image.flags.c_contiguous
    assert text is None
    assert boxes == [[1.0, 2.0, 3.0, 4.0]]


@pytest.mark.parametrize(
    ("image", "text", "boxes", "match"),
    [
        (np.zeros((48, 64), np.uint8), "cup", None, "RGB"),
        (np.zeros((48, 64, 4), np.uint8), "cup", None, "RGB"),
        (IMAGE, "cup", [[1.0, 2.0, 3.0]], "box"),
        (IMAGE, "", None, "prompt"),
        (IMAGE, None, [], "prompt"),
    ],
)
def test_bad_requests_are_rejected(
    module: Sam3SegmentationRuntime,
    backend: Any,
    image: np.ndarray,
    text: str | None,
    boxes: list[list[float]] | None,
    match: str,
) -> None:
    module.start()

    with pytest.raises(ValueError, match=match):
        module.segment(image, text, boxes=boxes)
    backend.return_value.segment.assert_not_called()


def test_inference_failure_is_wrapped(module: Sam3SegmentationRuntime, backend: Any) -> None:
    backend.return_value.segment.side_effect = RuntimeError("CUDA out of memory")
    module.start()

    with pytest.raises(Sam3Error, match="inference failed: RuntimeError: CUDA out of memory"):
        module.segment(IMAGE, "cup")
