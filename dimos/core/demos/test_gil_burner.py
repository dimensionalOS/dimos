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

import time

from pydantic import ValidationError
import pytest
from pytest_mock import MockerFixture

from dimos.core.demos.gil_burner import GilBurner, GilBurnerConfig


@pytest.mark.parametrize("settings", [{"share": -0.1}, {"share": 1.1}, {"hold_ms": 0}])
def test_invalid_workloads_fail_during_configuration(settings: dict[str, float]) -> None:
    with pytest.raises(ValidationError):
        GilBurnerConfig.model_validate(settings)


def test_zero_share_runs_without_a_burn_thread(mocker: MockerFixture) -> None:
    burn = mocker.spy(GilBurner, "_burn")
    with GilBurner(share=0):
        pass
    burn.assert_not_called()


def test_unstarted_burner_can_be_unloaded() -> None:
    burner = GilBurner()
    burner.stop()
    assert burner._module_closed


def test_a_neighbor_thread_waits_for_a_whole_hold() -> None:
    burner = GilBurner(share=0.5, hold_ms=40)
    burner.start()
    try:
        longest_wait = 0.0
        end = time.perf_counter() + 0.5
        while time.perf_counter() < end:
            start = time.perf_counter()
            time.sleep(0.001)
            longest_wait = max(longest_wait, time.perf_counter() - start - 0.001)
    finally:
        burner.stop()

    # Python code would have given the GIL up after 5 ms.
    assert longest_wait > 0.02
