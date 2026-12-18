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

"""Module RPC end to end: a viewer, a real relay, the bridge and modules in
the workers of a real coordinator, in declared and in local access."""

import asyncio
from collections.abc import AsyncIterator, Iterator
from dataclasses import dataclass
import importlib
import os
from pathlib import Path
import sys
from typing import Any

import numpy as np
import pytest

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.coordinator_rpc import CoordinatorRPC
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.hosted.protocol import run_coordinator_rpc_name, run_module_rpc_namespace
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.utils.asyncio_timeout import timeout
from dimos.web.relay_bridge import rpc_codec
from dimos.web.relay_bridge.e2e_support import attach_viewer
from dimos.web.relay_bridge.relay_bridge_module import RelayBridgeModule
from dimos.web.relay_bridge.wt_client import RelayClient, fetch_relay_info

pytestmark = pytest.mark.self_hosted

ROBOT_ID = "rpc-e2e"


class Arm(Module):
    @rpc
    def move(self, x: float, speed: float = 1.0) -> float:
        return x * speed

    @rpc
    def fail(self) -> None:
        raise ValueError("joint limit")

    @rpc
    def flip(self, image: Image) -> Image:
        return Image(image.data[::-1].copy(), image.format, image.frame_id, image.ts)

    @rpc
    def crash(self, marker: str) -> None:
        """Leave a line in the file `marker`, then die in the middle of the call."""
        with open(marker, "a") as file:
            file.write("started\n")
        os._exit(1)

    @rpc
    async def reach(self, goal: PoseStamped, tolerance: float | None = None) -> PoseStamped:
        await asyncio.sleep(0.01)
        return goal


class Gripper(Module):
    @rpc
    def grip(self, force: float) -> str:
        return f"gripping at {force} N"


@dataclass
class RefusedError(Exception):
    outcome: str
    code: str
    message: str


class Page:
    """What the SDK does for a page: calls on one stream, results by id."""

    def __init__(self, viewer: RelayClient) -> None:
        self._viewer = viewer
        self._frames = viewer.frames()
        self._n = 0

    async def call(self, method: str, arguments: Any = None, robot: str = ROBOT_ID) -> Any:
        self._n += 1
        meta = {"id": f"c-{self._n}", "method": method, "robot": robot}
        self._viewer.send_rpc(meta, rpc_codec.dumps(arguments))
        async with timeout(30):
            async for frame in self._frames:
                answer = frame.header.meta or {}
                if frame.header.ch != "@rpc" or answer["id"] != meta["id"]:
                    continue
                assert answer["robot"] == ROBOT_ID or robot != ROBOT_ID
                if "outcome" in answer:
                    raise RefusedError(answer["outcome"], answer["code"], answer["message"])
                return rpc_codec.loads(frame.payload)
        raise AssertionError("the relay connection ended")


def start(
    *,
    rpc_local: bool,
    hosted: bool = False,
    module: type[Module] = Arm,
    service_name: str | None = None,
) -> ModuleCoordinator:
    name = run_coordinator_rpc_name("rpc-e2e", "host-a") if hosted else service_name
    namespace = run_module_rpc_namespace("rpc-e2e", "host-a") if hosted else None
    bridge = RelayBridgeModule.blueprint(
        local_port=0,
        open_browser=False,
        web_build=False,  # tests must never trigger the npm-downloading build
        robot_id=ROBOT_ID,
        rpc_name="web" if hosted else None,
        rpcs=("Arm.move", "Gripper.grip", "Coordinator.list_modules"),
    )
    blueprint = autoconnect(module.blueprint(), bridge).solidify()
    coordinator = ModuleCoordinator.build(
        blueprint.global_config(n_workers=2, viewer="none", rpc_local=rpc_local),
        reserve_rpc_name=name if hosted else None,
        module_rpc_namespace=namespace,
    )
    # `dimos run` does this: it is how the bridge finds the modules by name.
    coordinator.start_rpc_service(name=name)
    # The service starts its handler thread on the first request. Asked here,
    # that thread belongs to the fixture and not to the first test that calls.
    CoordinatorRPC.connect(timeout=5.0, name=name).stop()
    return coordinator


@pytest.fixture(scope="class")
def declared() -> Iterator[ModuleCoordinator]:
    coordinator = start(rpc_local=False, hosted=True)
    try:
        yield coordinator
    finally:
        coordinator.stop()


@pytest.fixture(scope="class")
def local() -> Iterator[ModuleCoordinator]:
    coordinator = start(rpc_local=True)
    try:
        yield coordinator
    finally:
        coordinator.stop()


async def open_page(coordinator: ModuleCoordinator) -> AsyncIterator[Page]:
    endpoint = await asyncio.to_thread(coordinator.get_instance(RelayBridgeModule).relay_endpoint)
    info = await fetch_relay_info(endpoint["url"])
    async with await RelayClient.connect(info.wt_url, "viewer", insecure=True) as viewer:
        await viewer.hello()
        await attach_viewer(viewer, ROBOT_ID, [])
        yield Page(viewer)
    await asyncio.get_running_loop().shutdown_default_executor()


@pytest.fixture
async def declared_page(declared: ModuleCoordinator) -> AsyncIterator[Page]:
    async for page in open_page(declared):
        yield page


@pytest.fixture
async def local_page(local: ModuleCoordinator) -> AsyncIterator[Page]:
    async for page in open_page(local):
        yield page


async def refusal(call: Any) -> tuple[str, str]:
    with pytest.raises(RefusedError) as refused:
        await call
    return refused.value.outcome, refused.value.code


class TestDeclaredAccess:
    async def test_a_declared_method_runs_and_returns(self, declared_page: Page) -> None:
        assert await declared_page.call("Arm.move", {"x": 2, "speed": 3}) == 6.0
        assert await declared_page.call("Arm.move", [2.5]) == 2.5
        with pytest.raises(RefusedError) as refused:
            await declared_page.call("Arm.move", {"x": "far"})
        assert refused.value == RefusedError(
            "rejected", "bad_argument", "x: expected a number, got a string"
        )

    async def test_the_module_listing_is_declared_like_a_method(self, declared_page: Page) -> None:
        modules = await declared_page.call("Coordinator.list_modules")
        assert "move" in modules["Arm"]

    async def test_only_declared_methods_are_callable(self, declared_page: Page) -> None:
        for method in (
            "Arm.fail",
            "Arm.flip",
            "Arm.stop",
            "Arm.get_config",
            "Coordinator.shutdown",
        ):
            assert await refusal(declared_page.call(method)) == ("rejected", "not_allowed")

    async def test_a_declaration_covers_an_instance_that_starts_later(
        self, declared: ModuleCoordinator, declared_page: Page
    ) -> None:
        assert await refusal(declared_page.call("Gripper.grip", [5])) == (
            "rejected",
            "unknown_module",
        )
        await asyncio.to_thread(declared.load_blueprint, Gripper.blueprint())
        assert await declared_page.call("Gripper.grip", {"force": 5}) == "gripping at 5.0 N"

    async def test_a_call_names_the_robot_it_is_for(self, declared_page: Page) -> None:
        refused = declared_page.call("Arm.move", [1], robot="another-robot")
        assert await refusal(refused) == ("rejected", "robot_changed")


class TestLocalAccess:
    async def test_local_access_calls_every_rpc_of_every_module(
        self, local: ModuleCoordinator, local_page: Page
    ) -> None:
        assert await local_page.call("Arm.move", {"x": 2}) == 2.0
        # Not the lifecycle methods: stop would end the module for good.
        for method in ("Arm.stop", "Arm.build", "RelayBridgeModule.stop"):
            assert await refusal(local_page.call(method)) == ("rejected", "not_allowed")
        assert await local_page.call("Arm.move", {"x": 2}) == 2.0
        signatures = await local_page.call("Arm.get_rpc_signatures")
        move = next(info for info in signatures if info["name"] == "move")
        assert [(p["name"], p["type_name"]) for p in move["params"]] == [
            ("x", "float"),
            ("speed", "float"),
        ]
        assert move["return_type"] == "float"
        assert "return_annotation" not in move and "annotation" not in move["params"][0]
        # One of the bridge's own.
        assert (await local_page.call("RelayBridgeModule.relay_endpoint"))["robot"] == ROBOT_ID
        # The bridge lists the modules, so a page needs no name in advance.
        modules = await local_page.call("Coordinator.list_modules")
        assert sorted(modules) == ["Arm", "RelayBridgeModule"]
        assert {"move", "get_rpc_signatures"} <= set(modules["Arm"])
        assert not {"start", "stop", "build"} & set(modules["Arm"])
        with pytest.raises(RefusedError) as refused:
            await local_page.call("Arm.fail")
        assert refused.value == RefusedError("failed", "exception", "ValueError: joint limit")
        assert await refusal(local_page.call("Arm.vanish")) == ("rejected", "unknown_method")
        # A module started after the blueprint, on the page's existing session.
        assert await refusal(local_page.call("Gripper.grip", [1])) == ("rejected", "unknown_module")
        await asyncio.to_thread(local.load_blueprint, Gripper.blueprint())
        assert await local_page.call("Gripper.grip", [1.5]) == "gripping at 1.5 N"
        modules = await local_page.call("Coordinator.list_modules")
        assert sorted(modules) == ["Arm", "Gripper", "RelayBridgeModule"]
        assert "grip" in modules["Gripper"]

    async def test_messages_and_images_round_trip(self, local_page: Page) -> None:
        goal = rpc_codec.to_wire(PoseStamped(ts=3.0, frame_id="map", position=[1, 2, 3]))
        reached = await local_page.call("Arm.reach", {"goal": goal, "tolerance": None})
        assert reached == goal
        assert reached["pose"]["position"] == {"x": 1.0, "y": 2.0, "z": 3.0}

        pixels = np.random.default_rng(7).integers(0, 255, (1080, 1920, 3), dtype=np.uint8)
        image = rpc_codec.to_wire(Image(pixels, ImageFormat.RGB, "cam", 5.0))
        flipped = await local_page.call("Arm.flip", {"image": image})
        assert type(flipped["data"]) is bytes  # binary all the way: no base64, no list
        assert (flipped["height"], flipped["width"], flipped["encoding"]) == (1080, 1920, "rgb8")
        assert flipped["data"] == pixels[::-1].tobytes()
        # The result of one call is the argument of the next.
        restored = await local_page.call("Arm.flip", {"image": flipped})
        assert restored["data"] == pixels.tobytes()

    async def test_hundreds_of_calls_on_one_session(self, local_page: Page) -> None:
        for i in range(300):
            assert await local_page.call("Arm.move", [i, 2]) == 2.0 * i


@pytest.fixture
def crashing() -> Iterator[ModuleCoordinator]:
    """A stack of its own: the test kills one of its workers."""
    coordinator = start(rpc_local=True)
    try:
        yield coordinator
    finally:
        coordinator.stop()


@pytest.fixture
async def crashing_page(crashing: ModuleCoordinator) -> AsyncIterator[Page]:
    async for page in open_page(crashing):
        yield page


async def test_a_call_runs_once_when_its_module_dies_and_comes_back(
    crashing: ModuleCoordinator, crashing_page: Page, tmp_path: Path
) -> None:
    marker = tmp_path / "started"
    # The page learns at once that nothing will answer. The method may have run.
    refused = crashing_page.call("Arm.crash", [str(marker)])
    assert await refusal(refused) == ("unknown", "no_answer")
    await asyncio.to_thread(crashing.restart_module_by_name, "arm", reload_source=False)
    # The module is back at the same address, and the call is not sent to it again.
    assert await crashing_page.call("Arm.move", [2]) == 2.0
    assert marker.read_text() == "started\n"


@pytest.fixture
def reloadable(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> Iterator[tuple[Path, ModuleCoordinator]]:
    source = tmp_path / "web_rpc_reload_fixture.py"
    source.write_text(
        "from dimos.core.core import rpc\nfrom dimos.core.module import Module\n\n"
        "class Counter(Module):\n"
        "    @rpc\n"
        "    def count(self, x: int) -> int:\n"
        "        return x\n"
    )
    monkeypatch.syspath_prepend(str(tmp_path))
    counter = importlib.import_module(source.stem).Counter
    try:
        coordinator = start(rpc_local=True, module=counter, service_name="web-rpc-reload-test")
        try:
            yield source, coordinator
        finally:
            coordinator.stop()
    finally:
        sys.modules.pop(source.stem, None)


async def test_page_calls_the_new_signature_after_source_reload(
    reloadable: tuple[Path, ModuleCoordinator],
) -> None:
    source, coordinator = reloadable
    async for page in open_page(coordinator):
        assert await page.call("Counter.count", {"x": 2}) == 2
        source.write_text(
            source.read_text()
            .replace("x: int", "x: int, step: int")
            .replace("return x", "return x + step")
        )
        await asyncio.to_thread(coordinator.restart_module_by_name, "counter")
        assert await page.call("Counter.count", {"x": 2, "step": 3}) == 5
        assert await refusal(page.call("Counter.count", {"x": 2})) == ("rejected", "bad_argument")
