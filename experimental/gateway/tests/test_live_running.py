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

"""The live routes against a real running dimos: two namespaced copies of one module, each addressed by its id."""

import asyncio
from collections.abc import Iterator

from fastapi.testclient import TestClient
import pytest

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import Out
from dimos.porcelain.dimos import Dimos
from dimos.porcelain.remote_module_source import RemoteModuleSource
from experimental.gateway import live
from experimental.gateway.state import State


class TickerConfig(ModuleConfig):
    first: int = 0


class Ticker(Module):
    config: TickerConfig
    tick: Out[int]

    async def main(self):
        task = asyncio.create_task(self._publish())
        try:
            yield
        finally:
            task.cancel()

    async def _publish(self) -> None:
        count = self.config.first
        while True:
            await asyncio.sleep(0.05)
            self.tick.publish(count)
            count += 1


@pytest.fixture
def running(state: State) -> Iterator[Dimos]:
    """robot0's ticker counts from 1000, robot1's from 2000; the gateway reaches them over RPC, as it does a real run."""
    app = Dimos(n_workers=1)
    app.run(
        autoconnect(
            Ticker.blueprint(first=1000).namespace("robot0"),
            Ticker.blueprint(first=2000).namespace("robot1"),
        )
    )
    app._coordinator.start_rpc_service()

    def connect() -> Dimos:
        remote = Dimos()
        remote._source = RemoteModuleSource()
        return remote

    state.live = live.Live(connect, lambda: "run-1")
    try:
        yield app
    finally:
        app.stop()


def tick(client: TestClient, module_id: str) -> int:
    peeked = client.get(f"/active/modules/{module_id}/streams/tick/peek?timeout=5")
    assert peeked.status_code == 200, peeked.text
    return peeked.json()["value"]


def test_peek_restart_and_stop_by_module_id(client: TestClient, running: Dimos) -> None:
    assert {module["id"] for module in client.get("/active/modules").json()["modules"]} == {
        "robot0:ticker",
        "robot1:ticker",
    }
    assert 1000 <= tick(client, "robot0:ticker") < 2000
    assert tick(client, "robot1:ticker") >= 2000

    # restarting one robot's ticker with a new config starts it again counting from there; the other keeps going
    restarted = client.post(
        "/active/modules/robot0:ticker/restart", json={"config": {"first": 5000}}
    )
    assert restarted.json() == {"ok": True, "error": None}
    assert tick(client, "robot0:ticker") >= 5000
    assert 2000 <= tick(client, "robot1:ticker") < 5000

    assert client.post("/active/modules/robot1:ticker/stop").json() == {"ok": True, "error": None}
    assert [module["id"] for module in client.get("/active/modules").json()["modules"]] == [
        "robot0:ticker"
    ]
    assert client.get("/active/modules/robot1:ticker/streams/tick/peek").status_code == 404
    assert tick(client, "robot0:ticker") >= 5000
