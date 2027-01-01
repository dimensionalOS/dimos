# Copyright 2026-2027 Dimensional Inc.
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

import cbor2
import numpy as np
import pytest

from dimos.msgs.raw.std_msgs.Time import Time
from dimos.msgs.raw.world_msgs.CborObservation import CborObservation
from dimos.msgs.world_msgs.WorldState import WorldState
from dimos.sim2._sim2_test_helpers import device_entity
from dimos.sim2.constants import (
    ANGULAR_VELOCITY,
    LAYOUT,
    NS_PER_SECOND,
    ORIENTATION,
    PATH,
    WORLD_ID,
)
from dimos.sim2.projection import ROBOT, DeviceState
from dimos.sim2.sensors.sampling import Acquisition
from dimos.sim2.state import BODY_WIDTH, world_state


def _observation(entity: int, key: str, value: bytes) -> CborObservation:
    return CborObservation(entity_id=entity, key=key, value_length=len(value), value=value)


def acquisition(
    stamp: float,
    bodies: Mapping[str, Sequence[float]],
    *,
    robots: Sequence[str] = (),
    properties: Mapping[tuple[str, str], Any] = {},
    layout: bool = True,
) -> WorldState:
    """A complete wire sample, its body ids 1, 2, ... in order. Poses are xyzw and all unspecified rates are zero."""
    stamp_ns = round(stamp * NS_PER_SECOND)
    ids = {name: entity for entity, name in enumerate(bodies, start=WORLD_ID + 1)}
    rows = []
    for pose in bodies.values():
        assert len(pose) in (ORIENTATION.stop, ANGULAR_VELOCITY.stop, BODY_WIDTH)
        rows.extend([*pose, *([0.0] * (BODY_WIDTH - len(pose)))])
    observations = [_observation(entity, PATH, cbor2.dumps(name)) for name, entity in ids.items()]
    if layout:
        rows_layout = [[name, row, name in robots] for row, name in enumerate(bodies)]
        observations.append(_observation(WORLD_ID, LAYOUT, cbor2.dumps(rows_layout)))
    for (name, key), value in properties.items():
        observations.append(_observation(ids[name], key, cbor2.dumps(value)))
    template = WorldState(
        sequence=stamp_ns,
        timestamp=Time(sec=stamp_ns // NS_PER_SECOND, nsec=stamp_ns % NS_PER_SECOND),
        model_revision=1,
    )
    sample = world_state(
        template,
        list(ids.values()),
        np.asarray(rows, dtype=float).reshape(-1, BODY_WIDTH),
        [],
        np.zeros((0, 3)),
        observations,
    )
    return WorldState.lcm_decode(sample.lcm_encode())


POSE = (0, 0, 1, 0, 0, 0, 1)


def test_device_takes_its_first_sample_without_requesting_an_unavailable_snapshot() -> None:
    seen = DeviceState()

    class Reader:
        def subscribe(self, callback: Any) -> Any:
            self.callback = callback
            return lambda: None

    reader = Reader()

    def premature() -> WorldState:
        raise AssertionError("no snapshot before the first sample")

    seen.subscribe(reader, premature)
    assert not seen.due(Acquisition(50))
    reader.callback(acquisition(1.0, {"camera": POSE}))
    assert device_entity(seen, "camera") is not None


def test_device_rates_follow_source_time_and_never_repeat_a_paused_frame() -> None:
    seen = DeviceState()
    fast, slow = Acquisition(200), Acquisition(50)

    def due(ms: int) -> tuple[bool, bool]:
        seen.apply(acquisition(ms / 1000, {"imu": POSE}))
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
        seen.apply(acquisition(ms / 1000, {"imu": POSE}))
        return seen.due(timer)

    assert due(10)
    # The next run numbers its packets and its time from zero again, before the first run's next period.
    seen.restart()
    assert due(0)


@pytest.mark.parametrize("hz", [0, -1, float("inf"), float("nan")])
def test_a_sensor_rate_must_be_finite_and_positive(hz: float) -> None:
    with pytest.raises(ValueError, match="finite and positive"):
        Acquisition(hz)


def test_an_acquisition_time_before_the_epoch_is_rejected() -> None:
    sample = acquisition(1.0, {"imu": POSE})
    sample.timestamp.sec = -1
    with pytest.raises(ValueError, match="negative"):
        Acquisition(50).due(sample)


def test_a_world_without_mounted_hardware_still_projects_its_bodies() -> None:
    seen = DeviceState()
    seen.apply(acquisition(1.0, {"box": (1, 2, 3, 0, 0, 0, 1)}, layout=False))
    box = device_entity(seen, "box")
    assert box is not None and box.pose is not None and list(box.pose[:3]) == [1, 2, 3]
    assert ROBOT not in box.cbor


def test_robots_are_marked_and_each_frame_reaches_the_listeners() -> None:
    seen = DeviceState()
    frames: list[int] = []
    seen.on_frame(lambda world: frames.append(world.ts))
    seen.apply(acquisition(1.0, {"go2": POSE, "box": (1, 0, 0, 0, 0, 0, 1)}, robots=["go2"]))
    go2, box = device_entity(seen, "go2"), device_entity(seen, "box")
    assert go2 is not None and go2.cbor == {ROBOT: True}
    assert box is not None and box.cbor == {}
    assert frames == [NS_PER_SECOND]


def test_properties_follow_the_latest_frame_and_vanish_with_it() -> None:
    seen = DeviceState()
    bodies = {"box": POSE, "cart": POSE}
    seen.apply(acquisition(1.0, bodies, properties={("box", "thermal"): {"c": 20}}))
    box = device_entity(seen, "box")
    assert box is not None and box.cbor == {"thermal": {"c": 20}}
    seen.apply(acquisition(2.0, bodies, properties={("box", "thermal"): {"c": 21}}))
    assert box.cbor == {"thermal": {"c": 21}}
    seen.apply(acquisition(3.0, bodies))
    assert box.cbor == {}


def test_a_renamed_body_is_indexed_again() -> None:
    seen = DeviceState()
    seen.apply(acquisition(1.0, {"box": (1, 0, 0, 0, 0, 0, 1)}))
    seen.apply(acquisition(2.0, {"crate": (2, 0, 0, 0, 0, 0, 1)}))
    crate = device_entity(seen, "crate")
    assert device_entity(seen, "box") is None
    assert crate is not None and crate.pose is not None and crate.pose[0] == 2


def test_a_packet_the_mirror_drops_changes_nothing() -> None:
    seen = DeviceState()
    frames: list[int] = []
    seen.on_frame(lambda world: frames.append(world.ts))
    seen.apply(acquisition(2.0, {"box": (1, 0, 0, 0, 0, 0, 1)}))
    # Older than the newest packet seen.
    seen.apply(acquisition(1.0, {"box": (5, 0, 0, 0, 0, 0, 1)}))
    box = device_entity(seen, "box")
    assert box is not None and box.pose is not None and box.pose[0] == 1
    assert frames == [2 * NS_PER_SECOND]
