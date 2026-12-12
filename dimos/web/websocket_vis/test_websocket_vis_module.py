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

import base64
from collections.abc import Callable, Iterator
from typing import Any
from unittest.mock import AsyncMock
import zlib

import numpy as np
import pytest
from starlette.testclient import TestClient

from dimos.core.module import Module
from dimos.msgs.nav_msgs.OccupancyGrid import OccupancyGrid
from dimos.visualization.rerun.bridge import RerunBridgeModule
from dimos.visualization.rerun.constants import RerunOpenOption
from dimos.web.websocket_vis.websocket_vis_module import WebsocketVisModule


@pytest.fixture
def make_dashboard(
    monkeypatch: pytest.MonkeyPatch,
) -> Iterator[Callable[..., WebsocketVisModule]]:
    modules: list[Module] = []

    def make(rerun_open: RerunOpenOption | None, **overrides: Any) -> WebsocketVisModule:
        bridge = None
        if rerun_open is not None:
            bridge = RerunBridgeModule(pubsubs=[], rerun_open=rerun_open)
            modules.append(bridge)
        dashboard = WebsocketVisModule(**overrides)
        modules.append(dashboard)
        monkeypatch.setattr(dashboard, "_rerun_bridge", bridge)
        return dashboard

    yield make

    for module in reversed(modules):
        module.stop()


@pytest.mark.parametrize(
    ("rerun_open", "overrides", "open_browser", "status"),
    [
        ("web", {}, True, 200),
        ("both", {}, True, 200),
        ("native", {}, False, 404),
        ("none", {}, False, 404),
        (None, {}, False, 404),
        ("web", {"open_browser": False}, False, 200),
        ("both", {"show_rerun_dashboard": False}, True, 404),
        (None, {"open_browser": True, "show_rerun_dashboard": True}, True, 200),
    ],
)
def test_dashboard_follows_bridge_with_independent_overrides(
    make_dashboard: Callable[..., WebsocketVisModule],
    rerun_open: RerunOpenOption | None,
    overrides: dict[str, bool],
    open_browser: bool,
    status: int,
) -> None:
    dashboard = make_dashboard(rerun_open, **overrides)

    dashboard._resolve_viewer_settings()
    dashboard._create_server()
    with TestClient(dashboard.app) as client:
        response = client.get("/", follow_redirects=False)

    assert dashboard.config.open_browser is open_browser
    assert response.status_code == status


async def test_connect_gets_current_costmap_after_delta(
    make_dashboard: Callable[..., WebsocketVisModule], monkeypatch: pytest.MonkeyPatch
) -> None:
    dashboard = make_dashboard(None)
    dashboard._create_server()
    assert dashboard.sio is not None
    emit = AsyncMock()
    monkeypatch.setattr(dashboard.sio, "emit", emit)

    dashboard.costmap_encoder.full_update_interval = float("inf")
    cells = np.zeros((64, 128), dtype=np.int8)
    cells[32, 32] = 100
    dashboard._on_global_costmap(OccupancyGrid(grid=cells))
    cells[32, 96] = 100
    dashboard._on_global_costmap(OccupancyGrid(grid=cells))

    await dashboard.sio.handlers["/"]["connect"]("new", {})
    grid = emit.await_args.args[1]["costmap"]["grid"]
    assert grid["update_type"] == "full"
    pixels = zlib.decompress(base64.b64decode(grid["data"]))
    assert pixels[32 * 128 + 32] == pixels[32 * 128 + 96] == 100

    dashboard._on_global_costmap(OccupancyGrid(grid=cells))
    assert dashboard.vis_state["costmap"]["grid"]["update_type"] == "delta"
