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
from threading import Event, current_thread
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


Rig = tuple[wf.WavefrontFrontierExplorer, list[PoseStamped], MagicMock]


def is_cancel(goal: PoseStamped) -> bool:
    return all(math.isnan(v) for v in (goal.x, goal.y, goal.z))


@pytest.fixture
def rig(mocker: MockerFixture) -> Iterator[Rig]:
    explorer = wf.WavefrontFrontierExplorer(rpc_transport=MockRPC, num_no_gain_attempts=1)
    goals: list[PoseStamped] = []
    explorer.goal_request.subscribe(goals.append)
    frames = mocker.patch("dimos.agents.mcp.tool_stream.make_transport").return_value.publish
    explorer.latest_costmap = OccupancyGrid(grid=np.zeros((20, 20), dtype=np.int8), resolution=0.1)
    explorer.latest_odometry = PoseStamped()
    try:
        yield explorer, goals, frames
    finally:
        explorer.stop()
        explorer.goal_reached_event.set()
        if worker := explorer.exploration_thread:
            worker.join(timeout=5)
            assert not worker.is_alive()


@pytest.mark.parametrize("phase", ["goal-wait", "search", "subscriber"])
def test_direct_stop_cancels_at_once_and_releases_movement(
    rig: Rig, mocker: MockerFixture, phase: str
) -> None:
    explorer, goals, frames = rig
    busy, cancelled = Event(), Event()
    publish = mocker.spy(explorer.goal_request, "publish")
    states: list[bool] = []

    def select(*args: object) -> Vector3:
        if phase == "search":
            busy.set()
            cancelled.wait(5)
        return Vector3(1, 1, 0)

    def receive(goal: PoseStamped) -> None:
        if is_cancel(goal):
            cancelled.set()
        elif phase == "subscriber":
            check = publish.call_args.kwargs.get("cancelled", lambda: False)
            states.append(check())
            busy.set()
            cancelled.wait(5)
            states.append(check())
        else:
            busy.set()

    explorer.goal_request.subscribe(receive)
    mocker.patch.object(explorer, "get_exploration_goal", side_effect=select)
    explorer.begin_exploration()
    with ThreadPoolExecutor(1) as pool:
        try:
            assert busy.wait(2)
            assert pool.submit(explorer.stop_exploration).result(timeout=1)
        finally:
            cancelled.set()
    if phase == "subscriber":
        assert states == [False, True]
    *before, cancel = goals
    assert is_cancel(cancel) and [goal.x for goal in before] == ([] if phase == "search" else [1])
    cancel_guard = publish.call_args.kwargs.get("cancelled")
    assert callable(cancel_guard) and cancel_guard() is False
    assert frames.call_args.args[0]["method"] == TOOL_STREAM_STOPPED_METHOD


@pytest.mark.parametrize("phase", ["after-restart", "during-restart", "no-gain"])
def test_old_search_cannot_end_restarted_exploration(
    rig: Rig, mocker: MockerFixture, phase: str
) -> None:
    explorer, goals, frames = rig
    searching, resume, waiting = Event(), Event(), Event()
    replacement_sent = Event()
    choose = explorer.get_exploration_goal
    if phase == "no-gain":
        explorer.explored_goals.extend([Vector3(1, 1, 0)] * 6)
        mocker.patch.object(explorer, "last_costmap", explorer.latest_costmap)

    def receive(goal: PoseStamped) -> None:
        if goal.x == 2:
            replacement_sent.set()

    def select(pose: Vector3, costmap: OccupancyGrid) -> Vector3 | None:
        if searching.is_set():
            return Vector3(2, 2, 0)
        searching.set()
        resume.wait(5)
        if phase == "no-gain":
            return choose(pose, costmap)
        return Vector3(1, 1, 0)

    explorer.goal_request.subscribe(receive)
    mocker.patch.object(explorer, "get_exploration_goal", side_effect=select)
    mocker.patch.object(wf, "DEFAULT_THREAD_JOIN_TIMEOUT", 0)
    explorer.begin_exploration()
    old = explorer.exploration_thread
    assert old is not None
    try:
        assert searching.wait(2)
        assert "cancelled" in explorer.end_exploration()
        assert old.is_alive() and is_cancel(goals[-1])
        frames.assert_called_once()
        frames.reset_mock()
        if phase != "after-restart":
            lock, explore = explorer._goal_lock, explorer.explore

            def acquire() -> None:
                if not lock.acquire(blocking=False):
                    if current_thread() is old:
                        waiting.set()
                    assert lock.acquire(timeout=5)

            def restart() -> bool:
                # The old loop must contend with the restart before its replacement starts.
                resume.set()
                assert waiting.wait(2)
                return explore()

            observed = mocker.patch.object(explorer, "_goal_lock")
            observed.__enter__.side_effect = acquire
            observed.__exit__.side_effect = lock.__exit__
            mocker.patch.object(explorer, "explore", side_effect=restart)
        explorer.begin_exploration()
    finally:
        resume.set()
        old.join(timeout=5)
    assert not old.is_alive() and explorer.is_exploration_active()
    assert replacement_sent.wait(2)
    assert [goal.x for goal in goals[1:]] == [2]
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
    assert not goals
