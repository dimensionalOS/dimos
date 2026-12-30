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


"""Small fully named acquisitions for device tests without an engine."""

from collections.abc import Mapping, Sequence
from typing import Any

import numpy as np

from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.sim2._sim2_test_helpers import device_entity
from dimos.sim2.constants import NS_PER_SECOND
from dimos.sim2.projection import LAYOUT, DeviceState, property_row
from dimos.sim2.sensors.sampling import Acquisition
from dimos.sim2.state import (
    BODY_WIDTH,
    hashed_id,
    named_world_state,
    unix_time,
)


def acquisition(
    stamp: float, bodies: Mapping[str, Sequence[float]], *, robots: Sequence[str] = ()
) -> WorldState:
    """A complete wire sample. Poses are xyzw and all unspecified rates are zero."""
    stamp_ns = round(stamp * NS_PER_SECOND)
    layout = []
    rows = []
    for body, (name, pose) in enumerate(bodies.items()):
        layout.append([name, body, [], name in robots])
        assert len(pose) in (7, 13, 19)
        rows.extend([*pose, *([0.0] * (19 - len(pose)))])
    template = WorldState(
        header=SampleHeader(
            source_id=hashed_id("fixture"),
            sequence=stamp_ns,
            time_ns=stamp_ns,
        ),
        timestamp=unix_time(stamp_ns),
        model_revision=hashed_id("model"),
    )
    sample = named_world_state(
        template,
        list(bodies),
        np.asarray(rows, dtype=float).reshape(-1, BODY_WIDTH),
        properties=[property_row("world", LAYOUT, layout)],
    )
    return WorldState.lcm_decode(sample.lcm_encode())


def test_device_takes_its_first_sample_without_requesting_an_unavailable_snapshot() -> None:
    seen = DeviceState()

    class Reader:
        def subscribe(self, callback: Any) -> None:
            self.callback = callback

    reader = Reader()

    def premature() -> WorldState:
        raise AssertionError("no snapshot before the first sample")

    seen.subscribe(reader, premature)
    assert not seen.due(Acquisition(50))
    reader.callback(acquisition(1.0, {"camera": (0, 0, 1, 0, 0, 0, 1)}))
    assert device_entity(seen, "camera") is not None


def test_device_rates_follow_source_time_and_never_repeat_a_paused_frame() -> None:
    seen = DeviceState()
    fast, slow = Acquisition(200), Acquisition(50)

    def due(ms: int) -> tuple[bool, bool]:
        seen.apply(acquisition(ms / 1000, {"imu": (0, 0, 1, 0, 0, 0, 1)}))
        return seen.due(fast), seen.due(slow)

    assert due(0) == (True, True)
    assert due(2) == (False, False)
    assert due(4) == (False, False)
    # 5 ms periods on a 2 ms solver alternate between 6 and 4 ms.
    assert due(6) == (True, False)
    assert due(10) == (True, False)
    assert due(20) == (True, True)
    # A paused world repeats its frame, which is not a new reading.
    assert due(20) == (False, False)
    assert due(102) == (True, True)


def test_a_restarted_simulator_keeps_its_readers_sampling() -> None:
    seen = DeviceState()
    timer = Acquisition(50)

    def due(ms: int) -> bool:
        seen.apply(acquisition(ms / 1000, {"imu": (0, 0, 1, 0, 0, 0, 1)}))
        return seen.due(timer)

    assert due(10)
    # The next run numbers its packets and its time from zero again, before the first run's next period.
    seen.restart()
    assert due(0)


def test_a_world_without_mounted_hardware_still_projects_its_bodies() -> None:
    sample = acquisition(1.0, {"box": (1, 2, 3, 0, 0, 0, 1)})
    sample.cbor_observations = [prop for prop in sample.cbor_observations if prop.key != LAYOUT]
    sample.cbor_observations_length = len(sample.cbor_observations)
    seen = DeviceState()
    seen.apply(sample)
    box = device_entity(seen, "box")
    assert box is not None and box.pose is not None and list(box.pose[:3]) == [1, 2, 3]
