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
import math
from typing import Any

import pytest

from dimos.msgs.raw.world_msgs.JointState import JointState
from dimos.msgs.raw.world_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.SimActions import SimActions
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.sim2.projection import LAYOUT, DeviceState, JointTargets, property_row
from dimos.sim2.state import (
    BODY_WIDTH,
    WORLD,
    body_state,
    changes_from,
    entity_id,
    model_revision,
    path_observations,
    source_id,
    timestamp,
    wall_time_ns,
)


def acquisition(
    stamp: float,
    bodies: Mapping[str, Sequence[float]],
    *,
    joints: Mapping[str, float] | None = None,
    robots: Sequence[str] = (),
    odom: Mapping[str, str] | None = None,
    properties: Mapping[tuple[str, str], Any] | None = None,
) -> WorldState:
    """A complete wire sample. Poses are xyzw and all unspecified rates are zero."""
    stamp_ns = round(stamp * 1e9)
    layout = []
    names = list(joints or {})
    count = len(names)
    rows = []
    for i, (name, pose) in enumerate(bodies.items()):
        members = [j for j, path in enumerate(names) if path.startswith(name + "/")]
        layout.append([name, i, members, name in robots, (odom or {}).get(name)])
        assert len(pose) in (7, 13, 19)
        rows.append(body_state(name, [*pose, *([0.0] * (BODY_WIDTH - len(pose)))]))
    cbor = [*path_observations((*bodies, *names)), property_row(WORLD, LAYOUT, layout)]
    cbor.extend(
        property_row(entity_id(owner), k, v) for (owner, k), v in (properties or {}).items()
    )
    sample = WorldState(
        header=SampleHeader(source_id=source_id("fixture"), sequence=stamp_ns, time_ns=stamp_ns),
        timestamp=timestamp(stamp_ns),
        model_revision=model_revision("model"),
        bodies_length=len(rows),
        bodies=rows,
        joints_length=count,
        joints=[
            JointState(entity_id=entity_id(name), position=value)
            for name, value in (joints or {}).items()
        ],
        cbor_observations_length=len(cbor),
        cbor_observations=cbor,
    )
    return WorldState.lcm_decode(sample.lcm_encode())


@pytest.mark.parametrize("use_sim_time", [False, True])
def test_mounted_device_keeps_sim_clock_and_commands_named_rows(use_sim_time: bool) -> None:
    name = "main/right"
    hand = f"{name}/finger"

    def frame(t: float) -> WorldState:
        return acquisition(t, {name: (0, 0, 1, 0, 0, 0, 1)}, robots=(name,), joints={hand: t})

    first, missed, last = map(frame, (0.0, 0.01, 0.02))
    last.timestamp = timestamp(1_750_000_000_020_000_001)
    seen = DeviceState(use_sim_time=use_sim_time)

    class Reader:
        def subscribe(self, callback: Any) -> None:
            callback(first)
            callback(changes_from(missed, last))

    seen.subscribe(Reader(), lambda: last)
    assert seen.ts == (last.header.time_ns if use_sim_time else wall_time_ns(last))
    names, values = seen.joints(name)
    assert names == ["finger"] and values.tolist() == [[0.02, 0.0, 0.0]]
    cmd = seen.action(JointTargets(name, ("finger",), position=(0.04,)))
    message = SimActions.lcm_decode(cmd.lcm_encode())
    assert message.header.time_ns == message.apply_at_ns == last.header.time_ns
    assert message.duration_ns == 100_000_000
    (joint,) = message.joint_commands
    assert joint.joint_id == entity_id(hand)
    assert joint.position == 0.04
    assert all(math.isnan(value) for value in (joint.velocity, joint.effort, joint.kp, joint.kd))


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
    await asyncio.wait_for(ready, timeout=1.0)
    assert seen.entity("camera") is not None


def test_device_reindexes_renamed_joints_even_with_unchanged_mount_layout() -> None:
    seen = DeviceState()
    for i, name in enumerate(("a", "b")):
        seen.apply(
            acquisition(
                i, {"arm": (0, 0, 1, 0, 0, 0, 1)}, robots=("arm",), joints={f"arm/{name}": float(i)}
            )
        )
        assert seen.entity(f"arm/{name}") is not None
    assert seen.entity("arm/a") is None


async def test_device_rates_follow_source_time_and_never_repeat_a_paused_frame() -> None:
    seen = DeviceState()

    async def tick(reader: Any) -> float:
        return await asyncio.wait_for(anext(reader), timeout=1.0)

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
