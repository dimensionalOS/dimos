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
from unittest.mock import MagicMock

import numpy as np
import pytest
from pytest_mock import MockerFixture

from dimos.control.connection_source import ConnectionSource
from dimos.control.tasks.g1_sonic_wbc_task.g1_sonic_wbc_task import (
    G1SonicWBCTask,
    G1SonicWBCTaskConfig,
)
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import G1WholeBodyConnectionConfig


@pytest.fixture
def clock_check(mocker: MockerFixture) -> MagicMock:
    return mocker.patch(
        "dimos.control.tasks.g1_sonic_wbc_task.g1_sonic_wbc_task.require_jetson_clocks"
    )


@pytest.fixture
def sonic_pipeline(mocker: MockerFixture) -> MagicMock:
    pipeline: MagicMock = mocker.patch(
        "dimos.control.tasks.g1_sonic_wbc_task.g1_sonic_wbc_task.SonicPipeline"
    ).return_value
    pipeline.step.return_value = np.full(29, 0.1, dtype=np.float32)
    pipeline.snapshot.return_value = {"stream_active": False}
    return pipeline


@pytest.fixture
def sonic_model(tmp_path: Path, sonic_pipeline: MagicMock) -> Path:
    model = tmp_path / "model.onnx"
    model.touch()
    return model


@pytest.fixture
def task(
    sonic_model: Path, clock_check: MagicMock, request: pytest.FixtureRequest
) -> Iterator[G1SonicWBCTask]:
    source = ConnectionSource(
        G1WholeBodyConnectionConfig(), ["position_command"], ["joint_state", "imu"], 60.0
    )
    settings = getattr(request, "param", False)
    settings = {"webxr_enabled": settings} if isinstance(settings, bool) else settings
    task = G1SonicWBCTask(
        "sonic",
        G1SonicWBCTaskConfig(
            encoder_onnx=sonic_model,
            decoder_onnx=sonic_model,
            planner_onnx=sonic_model,
            simulation=True,
            **settings,
            auto_dry_run=False,
        ),
        source,
    )
    try:
        yield task
    finally:
        task.stop()
