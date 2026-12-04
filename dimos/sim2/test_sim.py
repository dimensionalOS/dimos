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

import asyncio
import subprocess
import sys
import time
from types import SimpleNamespace

from dimos_lcm.world_msgs import WorldObservations
import pytest

# Before importing the sim, whose spawn points register a USD schema on import.
pytest.importorskip("pxr")

from dimos.core.coordination.blueprints import Blueprint, autoconnect
from dimos.hardware.hardware_module import Mount
from dimos.robot.assets.model import UsdModel
from dimos.sim2 import sim as sim_module
from dimos.sim2.scene import LOGISTICS, TOY, Logistics
from dimos.sim2.sim import (
    HardwareSpec,
    SimulatedRobot,
    SimulatedRobotSpec,
    SimWorld,
    WorldMirror,
    WorldWriter,
    _stream_names,
    compose_usds,
    meeting,
    on_mount,
    sim,
    validate,
)
from dimos.utils.usd_utils.layers import usd_under_namespace

# The logistics room's frame a dog mounts on, and so the dog's namespace.
_SPOT = "logistics/dog"
_ROOM = UsdModel.from_file(LOGISTICS).usd.replace(
    'def Scope "spawns"',
    'def Xform "dog" {\n}\ndef Scope "spawns"',
    1,
)


def _dog(namespace: str = _SPOT) -> str:
    return usd_under_namespace(UsdModel.from_file(TOY).usd, namespace)


def test_a_world_needs_exactly_one_unmounted_usd_and_mounts_something_offers() -> None:
    refused = {
        "exactly one unmounted": [[(_dog(), _SPOT)], [(_ROOM, None), (_ROOM, None)]],
        r"mount frames \['cat'\]": [[(_ROOM, None), (_dog(), "cat")]],
        # A mounted USD holds its mount's path as its namespace, which is no frame anything else offers.
        r"mount frames \['logistics/cat'\]": [
            [(_ROOM, None), (_dog("logistics/cat"), "logistics/cat")]
        ],
    }
    for refusal, worlds in refused.items():
        for usds in worlds:
            with pytest.raises(ValueError, match=refusal):
                compose_usds(usds)


def test_the_sim_finds_parts_by_their_rpcs_names_robots_once_and_imports_no_engine() -> None:
    room = SimpleNamespace(rpcs={"get_usd", "attached_to", "get_hardware_transform_ids", "start"})
    dog = SimpleNamespace(
        rpcs={"get_usd", "attached_to", "get_hardware_transform_ids", "simulated_robot"}
    )
    other = SimpleNamespace(rpcs={"get_usd", "describe"})
    assert meeting(HardwareSpec, [room, dog, other]) == [room, dog]
    assert meeting(SimulatedRobotSpec, [room, dog, other]) == [dog]
    with pytest.raises(ValueError, match="duplicate"):
        validate(
            [
                SimulatedRobot("dog", UsdModel.from_file(TOY)),
                SimulatedRobot("dog", UsdModel.from_file(TOY)),
            ]
        )
    with pytest.raises(ValueError, match="namespace"):
        validate([SimulatedRobot("", UsdModel.from_file(TOY))])

    choice = sim({"mujoco": SimWorld.blueprint(), "other": SimWorld.blueprint()}, default="mujoco")
    assert (choice.name, choice.default, set(choice.choices)) == (
        "sim",
        "mujoco",
        {"mujoco", "other"},
    )
    assert all(isinstance(option, Blueprint) for option in choice.choices.values())
    # A mounted blueprint shares the sim streams and namespaces the rest.
    mounted = on_mount(autoconnect(Logistics.blueprint()), Mount("room/spot", "spot")).solidify()
    assert _stream_names(mounted) == {
        "spot/hardware_file_request",
        "spot/hardware_file_response",
        "tf",
        "tf_static",
        "world_observations",
    }
    code = (
        "import sys, dimos.sim2.sim; assert not [m for m in sys.modules if m.startswith('mujoco')]"
    )
    subprocess.run([sys.executable, "-c", code], check=True)


PERIOD = 0.05


def _started_world() -> WorldMirror:
    mirror, writer = WorldMirror(), WorldWriter()
    writer.add("world")
    mirror.apply(writer.end_frame(0.0))
    return mirror


class _BehindClock:
    """Wall time that moves two periods each time it is read, so a loop on it is always behind."""

    def __init__(self) -> None:
        self.now = 100.0

    def time(self) -> float:
        self.now += 2 * PERIOD
        return self.now

    def time_ns(self) -> int:
        return round(self.time() * 1e9)


def test_a_sensor_always_behind_its_rate_still_lets_the_loop_s_other_tasks_run(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    monkeypatch.setattr(sim_module, "time", _BehindClock())

    async def behind() -> int:
        handled = 0

        async def handler() -> None:
            nonlocal handled
            while True:
                await asyncio.sleep(0)
                handled += 1

        handling = asyncio.ensure_future(handler())
        ticks = 0
        async for _ in _started_world().ticks(1 / PERIOD):
            ticks += 1
            if ticks == 10:
                break
        handling.cancel()
        return handled

    assert asyncio.run(behind()) >= 5


def test_ticks_wait_for_the_first_frame_and_frames_are_stamped_in_wall_time() -> None:
    mirror, writer = WorldMirror(), WorldWriter()
    writer.add("world")

    async def first_tick() -> float:
        ticking = asyncio.ensure_future(anext(aiter(mirror.ticks(1 / PERIOD))))
        # Far more loop turns than a tick that did not wait for the frame would need.
        for _ in range(10):
            await asyncio.sleep(0)
        assert not ticking.done(), "it ticked before the world had a frame"
        mirror.apply(writer.end_frame(0.0))
        return await ticking

    before = time.time()
    assert before <= asyncio.run(first_tick()) <= time.time()

    # Rebased after falling behind, the next frame is stamped with wall time.
    writer.start_ns = time.time_ns() - round(60 * 1e9)
    before_ns = time.time_ns()
    writer.rebase(1.0)
    frame = writer.end_frame(1.0 + PERIOD)
    period_ns = round(PERIOD * 1e9)
    assert before_ns + period_ns <= frame.ts <= time.time_ns() + period_ns


def test_a_mirror_caught_up_from_a_snapshot_never_moves_back_to_older_frames() -> None:
    writer = WorldWriter()
    writer.add("box")
    still = [0.0] * 6

    def frame_at(x: float, sim_time: float) -> WorldObservations:
        writer.body_state("box", [x, 0, 0, 0, 0, 0, 1], still, still)
        return writer.end_frame(sim_time)

    first, second = frame_at(1.0, 0.1), frame_at(2.0, 0.2)
    mirror = WorldMirror()
    mirror._snapshot = writer.snapshot
    # The first frame it hears is older than the snapshot it catches up from.
    for late in (first, second):
        mirror.apply(late)
        box = mirror.entity("box")
        assert box is not None and box.pose is not None
        assert (mirror.frame, box.pose[0]) == (second.frame, 2.0)
    assert mirror.ts == second.ts
