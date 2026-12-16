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


"""Sensor timestamps and the Dex1 watchdog use independent clocks."""

from collections.abc import Iterator
from unittest.mock import MagicMock, Mock, call

import numpy as np
import pytest

from dimos.hardware.end_effectors.unitree.dex1.sim import Dex1Sim


@pytest.fixture
def hand() -> Iterator[Dex1Sim]:
    pytest.importorskip("pxr")
    device = Dex1Sim(side="left", source="left_dex1")
    try:
        yield device
    finally:
        device.stop()


def test_both_projections_keep_the_original_simulator_time(
    hand: Dex1Sim, monkeypatch: pytest.MonkeyPatch
) -> None:
    world = hand._world
    world.time = 123.456
    monkeypatch.setattr(
        world,
        "joints",
        lambda _: (
            ["finger_1_joint", "finger_2_joint"],
            np.array([[0.014, 0, -1.0], [0.014, 0, -1.0]]),
        ),
    )
    hand._read_motor()
    world.time += 0.006
    sample = hand.feedback(after=0)
    assert sample is not None
    received, shaft, fingers = sample
    assert shaft.ts == fingers.ts == pytest.approx(123.456)
    assert shaft.name == ["left_dex1/motor"]
    assert shaft.effort[0] < 0
    assert fingers.position == pytest.approx([0.014, 0.014])
    assert hand.feedback(after=received) is None


@pytest.mark.asyncio
async def test_stalled_world_still_wakes_the_watchdog_without_republishing_feedback(
    hand: Dex1Sim, monkeypatch: pytest.MonkeyPatch
) -> None:
    stream = MagicMock()
    stream.__anext__.side_effect = [TimeoutError, RuntimeError("end of stream")]
    ticks = Mock(return_value=stream)
    halt = Mock()
    monkeypatch.setattr(hand._world, "ticks", ticks)
    monkeypatch.setattr(hand, "halt", halt)
    hand._target = (1.0, 0.0)
    with pytest.raises(RuntimeError, match="end of stream"):
        await hand._publish_readings()
    assert ticks.call_args_list == [call(50.0), call(50.0)]
    halt.assert_called_once_with()
    assert hand.feedback(0) is None
