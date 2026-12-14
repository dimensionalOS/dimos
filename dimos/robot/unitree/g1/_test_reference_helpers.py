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

"""Deterministic external planner/scheduler boundaries for coordinator tests."""

from collections.abc import Callable
from concurrent.futures import Future
from typing import Any
from unittest.mock import MagicMock

import numpy as np
from numpy.typing import NDArray
import pytest
from pytest_mock import MockerFixture

from dimos.robot.unitree.g1 import motion_stream


@pytest.fixture
def learned_planner(mocker: MockerFixture) -> MagicMock:
    planner: MagicMock = mocker.patch.object(motion_stream, "SonicMotionPlanner").return_value
    executor = mocker.patch.object(motion_stream, "ThreadPoolExecutor").return_value

    def generate(context: NDArray[np.float64], **kwargs: Any) -> NDArray[np.float64]:
        poses = np.repeat(context[:1], 80, axis=0)
        poses[:, :3] += np.arange(80)[:, None] / 50 * kwargs["speed"] * kwargs["movement"]
        return poses

    def submit(function: Callable[..., Any], *args: Any, **kwargs: Any) -> Future[Any]:
        result: Future[Any] = Future()
        result.set_result(function(*args, **kwargs))
        return result

    planner.generate.side_effect = generate
    executor.submit.side_effect = submit
    return planner
