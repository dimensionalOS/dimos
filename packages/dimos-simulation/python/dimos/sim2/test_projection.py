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

import asyncio
from collections.abc import Mapping, Sequence
from typing import Any

import numpy as np

from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.ActionCommand import ActionCommand
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.sim2.projection import LAYOUT, DeviceState, JointTargets, property_row
from dimos.sim2.state import (
    BODY_WIDTH,
    JOINT_WIDTH,
    changes_from,
    entity_ids,
    hashed_id,
    named_world_state,
)


def acquisition(
    stamp: float,
    bodies: Mapping[str, Sequence[float]],
    *,
    joints: Mapping[str, float] | None = None,
    robots: Sequence[str] = (),
    odom: Mapping[str, str] | None = None,
    properties: Mapping[tuple[str, str], Any] | None = None,
    clock: str = "test",
) -> WorldState:
    """A complete wire sample. Poses are xyzw and all unspecified rates are zero."""
    stamp_ns = round(stamp * 1e9)
    layout = []
    names = list(joints or {})
    count = len(names)
    rows = []
    for body, (name, pose) in enumerate(bodies.items()):
        members = [joint for joint, path in enumerate(names) if path.startswith(name + "/")]
        layout.append([name, body, members, name in robots, (odom or {}).get(name)])
        assert len(pose) in (7, 13, 19)
        rows.extend([*pose, *([0.0] * (19 - len(pose)))])
    cbor = [property_row("world", LAYOUT, layout)]
    cbor.extend(property_row(owner, k, v) for (owner, k), v in (properties or {}).items())
    template = WorldState(
        header=SampleHeader(
            clock_id=hashed_id(clock),
            source_id=hashed_id("fixture"),
            sequence=stamp_ns,
            time_ns=stamp_ns,
        ),
        acquired_at_wall_ns=stamp_ns,
        model_revision=hashed_id("model"),
    )
    sample = named_world_state(
        template,
        list(bodies),
        np.asarray(rows, dtype=float).reshape(-1, BODY_WIDTH),
        names,
        np.column_stack((list((joints or {}).values()), np.zeros(count), np.zeros(count))).reshape(
            -1, JOINT_WIDTH
        ),
        cbor,
    )
    return WorldState.lcm_decode(sample.lcm_encode())


def test_mounted_device_keeps_sim_clock_and_commands_its_joints_by_id() -> None:
    name = "main/right"
    hand = f"{name}/finger"

    def frame(t: float) -> WorldState:
        return acquisition(t, {name: (0, 0, 1, 0, 0, 0, 1)}, robots=(name,), joints={hand: t})

    first, missed, last = map(frame, (0.0, 0.01, 0.02))
    last.acquired_at_wall_ns = 1_750_000_000_020_000_001
    seen = DeviceState()

    class Reader:
        def subscribe(self, callback: Any) -> None:
            callback(first)
            callback(changes_from(missed, last))

    seen.subscribe(Reader(), lambda: last)
    assert seen.ts == last.acquired_at_wall_ns
    names, values = seen.joints(name)
    assert names == ["finger"] and values.tolist() == [[0.02, 0.0, 0.0]]
    cmd = seen.action(JointTargets(name, ("finger",), position=(0.04,)), valid_for_ns=1)
    message = ActionCommand.lcm_decode(cmd.lcm_encode())
    assert message.header.clock_id == last.header.clock_id
    assert message.apply_at_ns == last.header.time_ns
    assert message.valid_until_ns > message.apply_at_ns
    assert list(message.joint_commands[0].joint_ids) == [entity_ids(last)[hand]]


async def test_device_waits_for_first_sample_without_requesting_an_unavailable_snapshot() -> None:
    seen = DeviceState()

    class Reader:
        def subscribe(self, callback: Any) -> None:
            self.callback = callback

    reader = Reader()

    def premature() -> WorldState:
        raise AssertionError("no snapshot before the first sample")

    seen.subscribe(reader, premature)
    ready = asyncio.create_task(seen.ready())
    await asyncio.sleep(0)
    assert not ready.done()
    reader.callback(acquisition(1.0, {"camera": (0, 0, 1, 0, 0, 0, 1)}))
    await ready
    assert seen.entity("camera") is not None


def test_device_reindexes_renamed_joints_even_with_unchanged_mount_layout() -> None:
    seen = DeviceState()
    for stamp, name in enumerate(("a", "b")):
        seen.apply(
            acquisition(
                stamp,
                {"arm": (0, 0, 1, 0, 0, 0, 1)},
                robots=("arm",),
                joints={f"arm/{name}": float(stamp)},
            )
        )
        assert seen.entity(f"arm/{name}") is not None
    assert seen.entity("arm/a") is None


async def test_device_rates_follow_source_time_and_never_repeat_a_paused_frame() -> None:
    seen = DeviceState()

    async def tick(reader: Any) -> float:
        return await anext(reader)

    def update(ms: int) -> None:
        seen.apply(acquisition(ms / 1000, {"imu": (0, 0, 1, 0, 0, 0, 1)}))

    fast, slow = seen.ticks(200), seen.ticks(50)
    update(0)
    assert await tick(fast) == await tick(slow) == 0
    waiting = asyncio.create_task(tick(slow))
    update(2)
    due = asyncio.create_task(tick(fast))
    await asyncio.sleep(0)
    update(4)
    await asyncio.sleep(0)
    assert not due.done()
    update(6)
    assert await due == 0.006
    # 5 ms periods on a 2 ms solver alternate between 6 and 4 ms.
    update(10)
    assert await tick(fast) == 0.01
    assert not waiting.done()
    update(20)
    assert await waiting == await tick(fast) == 0.02
    update(20)
    paused = asyncio.create_task(tick(fast))
    await asyncio.sleep(0)
    await asyncio.sleep(0)
    assert not paused.done()
    update(102)
    assert await paused == 0.102
    assert await tick(slow) == 0.102
    await fast.aclose()
    await slow.aclose()


def test_a_joints_own_properties_reach_its_entity() -> None:
    seen = DeviceState()
    seen.apply(
        acquisition(
            0.0,
            {"arm": (0, 0, 1, 0, 0, 0, 1)},
            robots=("arm",),
            joints={"arm/elbow": 0.0},
            properties={("arm/elbow", "temperature"): 41.5},
        )
    )
    elbow = seen.entity("arm/elbow")
    assert elbow is not None and elbow.cbor["temperature"] == 41.5
    assert (seen.ids["arm/elbow"], "temperature", 41.5) in seen.received


async def test_a_restarted_simulator_keeps_its_readers_ticking() -> None:
    seen = DeviceState()
    reader = seen.ticks(50)

    def update(ms: int, clock: str) -> None:
        seen.apply(acquisition(ms / 1000, {"imu": (0, 0, 1, 0, 0, 0, 1)}, clock=clock))

    update(10, "first")
    assert await anext(reader) == 0.01
    waiting = asyncio.create_task(anext(reader))
    await asyncio.sleep(0)
    # The new clock restarts at zero, before the first clock's next period.
    update(0, "restarted")
    assert await waiting == 0.0
    await reader.aclose()


def test_a_world_without_mounted_hardware_still_projects_its_bodies() -> None:
    sample = acquisition(1.0, {"box": (1, 2, 3, 0, 0, 0, 1)})
    sample.cbor_observations = [prop for prop in sample.cbor_observations if prop.key != LAYOUT]
    sample.cbor_observations_length = len(sample.cbor_observations)
    seen = DeviceState()
    seen.apply(sample)
    box = seen.entity("box")
    assert box is not None and list(box.pose[:3]) == [1, 2, 3]
