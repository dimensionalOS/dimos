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

from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.control_msgs.ActionCommand import ActionCommand
from dimos.msgs.raw.sensor_msgs.JointState import JointState
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.sim2.projection import ACQUIRED, LAYOUT, DeviceState, JointTargets, property_row
from dimos.sim2.state import changes_from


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
        rows.extend([*pose, *([0.0] * (19 - len(pose)))])
    cbor = [property_row("world", LAYOUT, layout), property_row("world", ACQUIRED, stamp_ns)]
    cbor.extend(property_row(owner, k, v) for (owner, k), v in (properties or {}).items())
    sample = WorldState(
        header=SampleHeader(
            clock_id="test", source_id="fixture", sequence=stamp_ns, time_ns=stamp_ns
        ),
        model_revision="model",
        body_ids_length=len(bodies),
        body_ids=list(bodies),
        body_values=rows,
        body_values_length=len(rows),
        joint_truth=JointState(
            name_length=count,
            name=names,
            position_length=count,
            velocity_length=count,
            effort_length=count,
            position=list((joints or {}).values()),
            velocity=[0.0] * count,
            effort=[0.0] * count,
        ),
        cbor_observations_length=len(cbor),
        cbor_observations=cbor,
    )
    return WorldState.lcm_decode(sample.lcm_encode())


def test_mounted_device_keeps_sim_clock_and_commands_named_rows() -> None:
    name = "main/right"
    hand = f"{name}/finger"

    def frame(t: float) -> WorldState:
        return acquisition(t, {name: (0, 0, 1, 0, 0, 0, 1)}, robots=(name,), joints={hand: t})

    first, missed, last = map(frame, (0.0, 0.01, 0.02))
    seen = DeviceState()

    class Reader:
        def subscribe(self, callback: Any) -> None:
            callback(first)
            callback(changes_from(missed, last))

    seen.subscribe(Reader(), lambda: last)
    names, values = seen.joints(name)
    assert names == ["finger"] and values.tolist() == [[0.02, 0.0, 0.0]]
    cmd = seen.action(JointTargets(name, ("finger",), position=(0.04,)))
    message = ActionCommand.lcm_decode(cmd.lcm_encode())
    assert message.header.clock_id == last.header.clock_id
    assert message.apply_at_ns == last.header.time_ns
    assert message.valid_until_ns > message.apply_at_ns
    assert list(message.joint_commands[0].joint_names) == [hand]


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


def test_rate_limited_frame_listener_uses_simulation_time_and_preserves_acquisition_time() -> None:
    seen = DeviceState()
    every: list[float] = []
    sampled: list[float] = []
    seen.on_frame(lambda frame: every.append(frame.time))
    seen.on_frame(lambda frame: sampled.append(frame.time), rate_hz=50.0)
    for index, ms in enumerate((0, 12, 20, 28, 40)):
        frame = acquisition(10.0 + index, {"hand": (0, 0, 1, 0, 0, 0, 1)})
        frame.header.time_ns = ms * 1_000_000
        seen.apply(frame)
    assert every == [10, 11, 12, 13, 14]
    assert sampled == [10, 12, 14]
