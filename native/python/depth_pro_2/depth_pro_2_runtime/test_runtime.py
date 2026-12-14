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

"""Runtime behaviour with the model mocked: no GPU, weights or torch needed."""

from __future__ import annotations

from collections.abc import Iterator
import inspect
from typing import Any

import depth_pro_2_runtime.runtime as runtime_module
from depth_pro_2_runtime.runtime import DepthPro2Runtime
import numpy as np
import pytest
from pytest_mock import MockerFixture

from dimos.experimental.isolated_python.bootstrap import validate_runtime
from dimos.models.depth.depth_pro_2 import DepthPro2, DepthPro2Config, DepthPro2Error

IMAGE = np.zeros((48, 64, 3), np.uint8)
K = [50.0, 0.0, 32.0, 0.0, 50.0, 24.0, 0.0, 0.0, 1.0]


@pytest.fixture
def backend(mocker: MockerFixture) -> Any:
    create = mocker.patch.object(runtime_module, "_create_backend")
    create.return_value.device = "cpu"
    create.return_value.depth.side_effect = lambda image, fx: np.full(
        image.shape[:2], 1.25, np.float32
    )
    return create


@pytest.fixture
def module(backend: Any) -> Iterator[DepthPro2Runtime]:
    values = DepthPro2Config(model="depthpro2-s").model_dump(exclude={"rpc_transport", "g"})
    instance = DepthPro2Runtime(_isolated_python_runtime=True, **values)
    try:
        yield instance
    finally:
        instance.stop()


def test_runtime_implements_the_host_contract() -> None:
    validate_runtime(DepthPro2, DepthPro2Runtime)
    assert inspect.signature(DepthPro2.estimate) == inspect.signature(DepthPro2Runtime.estimate)


def test_start_loads_the_model_once(module: DepthPro2Runtime, backend: Any) -> None:
    module.start()
    module.start()
    backend.assert_called_once_with(module.config)


def test_load_failure_is_explicit(module: DepthPro2Runtime, backend: Any) -> None:
    backend.side_effect = OSError("no weights")
    with pytest.raises(DepthPro2Error, match="failed to load Depth Pro 2.*no weights"):
        module.start()


def test_estimate_before_start_fails(module: DepthPro2Runtime) -> None:
    with pytest.raises(DepthPro2Error, match="not been started"):
        module.estimate(IMAGE, K)


def test_a_pinhole_picture_goes_to_the_model_with_its_fx(
    module: DepthPro2Runtime, backend: Any
) -> None:
    module.start()
    depth = module.estimate(IMAGE, K)
    assert depth.shape == (48, 64) and depth.dtype == np.float32
    np.testing.assert_allclose(depth, 1.25)
    image, fx = backend.return_value.depth.call_args.args
    assert image.shape == (48, 64, 3) and fx == 50.0


def test_a_distorted_picture_is_straightened_on_a_larger_canvas(
    module: DepthPro2Runtime, backend: Any
) -> None:
    module.start()
    depth = module.estimate(IMAGE, K, [0.4, 0.2, 0.0, 0.0, 0.0], "plumb_bob")
    image, fx = backend.return_value.depth.call_args.args
    assert image.shape[0] >= 48 and image.shape[1] >= 64 and fx == 50.0
    assert depth.shape == (48, 64)
    assert depth[24, 32] == pytest.approx(1.25)


@pytest.mark.parametrize(
    ("image", "K", "match"),
    [
        (np.zeros((48, 64), np.uint8), K, "RGB"),
        (IMAGE, K[:4], "3x3"),
    ],
)
def test_bad_requests_are_rejected(
    module: DepthPro2Runtime, image: Any, K: list[float], match: str
) -> None:
    module.start()
    with pytest.raises(ValueError, match=match):
        module.estimate(image, K)
