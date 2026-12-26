# Copyright 2025-2026 Dimensional Inc.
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

from collections.abc import Iterator
from concurrent.futures import ThreadPoolExecutor
import math
from threading import Event
from unittest.mock import MagicMock, patch

import numpy as np
import pytest
from pytest_mock import MockerFixture

from dimos.agents.mcp.tool_stream import TOOL_STREAM_STOPPED_METHOD
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.OccupancyGrid import OccupancyGrid
from dimos.navigation.experimental.frontier_exploration import (
    wavefront_frontier_goal_selector as wf,
)
from dimos.protocol.rpc.spec import RPCSpec


class MockRPC(MagicMock, RPCSpec):
    """Keep RPC local to the test."""


Rig = tuple[wf.WavefrontFrontierExplorer, MagicMock, MagicMock]


@pytest.fixture
def rig(mocker: MockerFixture) -> Iterator[Rig]:
    explorer = wf.WavefrontFrontierExplorer(rpc_transport=MockRPC)
    goals = mocker.patch.object(explorer.goal_request, "publish")
    frames = mocker.patch("dimos.agents.mcp.tool_stream.make_transport").return_value.publish
    explorer.latest_costmap = OccupancyGrid(grid=np.zeros((20, 20), dtype=np.int8), resolution=0.1)
    explorer.latest_odometry = PoseStamped()
    try:
        yield explorer, goals, frames
    finally:
        explorer.goal_reached_event.set()
        explorer.stop()


@pytest.mark.parametrize("searching", [False, True], ids=["goal-wait", "search"])
def test_direct_stop_cancels_at_once_and_releases_movement(
    rig: Rig, mocker: MockerFixture, searching: bool
) -> None:
    explorer, goals, frames = rig
    busy, cancelled = Event(), Event()

    def select(*args: object) -> Vector3:
        if searching:
            busy.set()
            cancelled.wait(5)  # ends only once the cancel is out
        return Vector3(1, 1, 0)

    goals.side_effect = lambda goal: (cancelled if math.isnan(goal.x) else busy).set()
    mocker.patch.object(explorer, "get_exploration_goal", side_effect=select)
    explorer.begin_exploration()
    assert busy.wait(2)
    with ThreadPoolExecutor(1) as pool:
        assert pool.submit(explorer.stop_exploration).result(timeout=1)
    *before, cancel = (call.args[0].x for call in goals.call_args_list)
    assert math.isnan(cancel) and before == ([] if searching else [1])
    assert frames.call_args.args[0]["method"] == TOOL_STREAM_STOPPED_METHOD


@pytest.mark.parametrize("during_start", [False, True], ids=["after-restart", "during-restart"])
def test_old_search_cannot_release_new_movement_hold(
    rig: Rig, mocker: MockerFixture, during_start: bool
) -> None:
    explorer, goals, frames = rig
    searching, resume = Event(), Event()

    def select(*args: object) -> Vector3:
        if searching.is_set():
            return Vector3(2, 2, 0)
        searching.set()
        resume.wait(5)
        return Vector3(1, 1, 0)

    mocker.patch.object(explorer, "get_exploration_goal", side_effect=select)
    mocker.patch.object(wf, "DEFAULT_THREAD_JOIN_TIMEOUT", 0)
    explorer.begin_exploration()
    old = explorer.exploration_thread
    assert old is not None and searching.wait(2)
    try:
        assert "cancelled" in explorer.end_exploration()
        assert old.is_alive() and math.isnan(goals.call_args.args[0].x)
        frames.reset_mock()
        explore = explorer.explore

        def restart() -> bool:
            # Let the old search finish between opening the new stream and starting its loop.
            resume.set()
            old.join(timeout=0.25)
            return explore()

        if during_start:
            mocker.patch.object(explorer, "explore", side_effect=restart)
        explorer.begin_exploration()
    finally:
        resume.set()
        old.join(timeout=2)
    assert not old.is_alive() and explorer.is_exploration_active()
    assert all(call.args[0].x != 1 for call in goals.call_args_list)
    frames.assert_not_called()
    explorer.end_exploration()
    frames.assert_called_once()


def test_restart_before_end_returns_keeps_movement_hold(rig: Rig, mocker: MockerFixture) -> None:
    explorer, _, frames = rig
    mocker.patch.object(explorer, "get_exploration_goal", return_value=Vector3(1, 1, 0))
    explorer.begin_exploration()
    stop = explorer.stop_exploration

    def stop_and_restart() -> bool:
        stopped = stop()
        frames.assert_called_once()
        frames.reset_mock()
        explorer.begin_exploration()
        return stopped

    with patch.object(explorer, "stop_exploration", stop_and_restart):
        explorer.end_exploration()
    assert explorer.is_exploration_active()
    frames.assert_not_called()
    explorer.end_exploration()
    frames.assert_called_once()


def test_stop_before_first_position_sends_nothing(rig: Rig) -> None:
    explorer, goals, _ = rig
    explorer.latest_odometry = None
    assert explorer.explore()
    assert explorer.stop_exploration()
    goals.assert_not_called()
