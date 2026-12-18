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
from contextlib import aclosing
from unittest.mock import AsyncMock, Mock

import numpy as np
import pytest

from dimos.hardware.end_effectors.unitree.dex1.sim import Dex1Sim
from dimos.sim2.test_projection import acquisition


@pytest.fixture
def hand() -> Iterator[Dex1Sim]:
    pytest.importorskip("pxr")
    device = Dex1Sim(side="left", source="left_dex1", instance_name="left/dex1")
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
    wait = AsyncMock(side_effect=[TimeoutError, RuntimeError("end of stream")])
    halt = Mock()
    monkeypatch.setattr(hand._sample_ready, "wait", wait)
    monkeypatch.setattr(hand, "halt", halt)
    hand._target = (1.0, 0.0)
    with pytest.raises(RuntimeError, match="end of stream"):
        await hand._publish_readings()
    halt.assert_called_once_with()
    assert hand.feedback(0) is None


@pytest.mark.asyncio
async def test_delayed_publisher_keeps_the_50_hz_acquisition_and_its_joint_values(
    hand: Dex1Sim, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(hand, "world", Mock(), raising=False)
    monkeypatch.setattr(hand._world, "subscribe", Mock())
    async with aclosing(hand.main()) as frames:
        await anext(frames)
        # Deliver a burst before allowing the publisher to run. At 50 Hz the
        # 20 ms frame is the latest acquisition, even after 28 ms has arrived.
        for ms in (0, 12, 20, 28):
            hand._world.apply(
                acquisition(
                    ms / 1000,
                    {"left": (0, 0, 1, 0, 0, 0, 1)},
                    robots=("left",),
                    joints={f"left/finger_{i}_joint": ms / 2000 for i in (1, 2)},
                )
            )
        sample = hand.feedback(after=0)
        assert sample is not None
        _, shaft, fingers = sample
        assert shaft.ts == fingers.ts == pytest.approx(0.020)
        assert fingers.position == pytest.approx([0.010, 0.010])
