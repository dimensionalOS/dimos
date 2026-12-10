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

"""When the RoboLab runner pauses the sim: the arm at its target, or at rest short of it.

The runner runs inside RoboLab's Python, so its RoboLab import is stubbed here.
"""

from __future__ import annotations

from collections import deque
import importlib.util
from pathlib import Path
import sys
import types
from typing import Any

import numpy as np
import pytest

_RUNNER = Path(__file__).parent / "runner" / "dimos_client.py"
SETTLE_STEPS = 15
TARGET = np.zeros(7)


@pytest.fixture(scope="module")
def runner() -> types.ModuleType:
    base_client = types.ModuleType("robolab.eval.base_client")
    base_client.InferenceClient = object  # type: ignore[attr-defined]
    stubs = {
        "robolab": types.ModuleType("robolab"),
        "robolab.eval": types.ModuleType("robolab.eval"),
        "robolab.eval.base_client": base_client,
    }
    saved = {name: sys.modules.get(name) for name in stubs}
    sys.modules.update(stubs)
    try:
        spec = importlib.util.spec_from_file_location("robolab_runner_dimos_client", _RUNNER)
        assert spec is not None and spec.loader is not None
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    finally:
        for name, old in saved.items():
            if old is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = old
    return module


def _client(runner: types.ModuleType, history: list[np.ndarray], steps_since_change: int) -> Any:
    """A DimosClient with only what ``_settled`` reads, its last joint readings in ``history``."""
    client = object.__new__(runner.DimosClient)
    client._settle_steps = SETTLE_STEPS
    client._joint_tolerance = 0.01
    client._rest_travel = 0.002
    client._target = TARGET.copy()
    client._steps_since_change = steps_since_change
    client._recent = deque(history, maxlen=SETTLE_STEPS + 1)
    return client


def _still_at(offset: float, steps: int = SETTLE_STEPS + 1) -> list[np.ndarray]:
    return [TARGET + offset for _ in range(steps)]


def test_an_arm_at_its_target_pauses(runner: types.ModuleType) -> None:
    client = _client(runner, _still_at(0.005), SETTLE_STEPS)
    assert client._settled(TARGET + 0.005)


def test_an_arm_held_short_of_its_target_by_a_load_pauses_once_still(
    runner: types.ModuleType,
) -> None:
    # A wrist bent 0.03 rad by a mug: outside the tolerance, but not moving.
    client = _client(runner, _still_at(0.03), SETTLE_STEPS)
    assert client._settled(TARGET + 0.03)


def test_an_arm_still_moving_toward_its_target_does_not_pause(runner: types.ModuleType) -> None:
    history = [TARGET + 0.05 - 0.001 * step for step in range(SETTLE_STEPS + 1)]
    client = _client(runner, history, SETTLE_STEPS)
    assert not client._settled(history[-1])


def test_rest_is_judged_only_over_a_full_window(runner: types.ModuleType) -> None:
    client = _client(runner, _still_at(0.03, steps=SETTLE_STEPS - 3), SETTLE_STEPS)
    assert not client._settled(TARGET + 0.03)


def test_nothing_pauses_before_the_target_has_held_for_the_settle_steps(
    runner: types.ModuleType,
) -> None:
    client = _client(runner, _still_at(0.0), SETTLE_STEPS - 1)
    assert not client._settled(TARGET)
