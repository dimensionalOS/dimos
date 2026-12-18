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

"""When a sensor's reading is too far off wall time to send."""

import time
from typing import Any

import pytest

pytest.importorskip("pxr")
pytest.importorskip("mujoco._usd")


def test_a_reading_off_wall_time_by_more_than_its_tolerance_is_dropped_and_warned_once(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    from dimos.packages.sim2.modules.imu.module import SimImu
    from dimos.packages.sim2.protocols import sim as sim_protocol

    imu = SimImu(instance_name="dog/imu/simimu", attached_to="imu")
    warned: list[str] = []
    monkeypatch.setattr(sim_protocol.logger, "warning", warned.append)
    now = time.time()

    class _HeldClock:
        """The time module, with wall time held still so how long the calls take never moves a reading off it."""

        def __getattr__(self, name: str) -> Any:
            return getattr(time, name)

        def time(self) -> float:
            return now

    monkeypatch.setattr(sim_protocol, "time", _HeldClock())
    period = 1 / imu.config.rate_hz
    try:
        sent = [imu.on_time("imu", stamp, period, None) for stamp in (now, now - 1, now - 1)]
        sent.append(imu.on_time("imu", now, period, None))
        sent.append(imu.on_time("imu", now - 1, period, None))
        tolerated = imu.on_time("imu", now - 1, period, 2.0)
    finally:
        imu.stop()

    assert sent == [True, False, False, True, False]
    # Once when it fell behind, and again only after it had caught up.
    assert len(warned) == 2
    assert tolerated
