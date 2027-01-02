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
from dataclasses import dataclass
import math
from threading import Event
from unittest.mock import MagicMock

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

TIMEOUT = 5.0
STOP_DEADLINE = 1.0


class MockRPC(MagicMock, RPCSpec):
    """Keep RPC local to the test."""


@dataclass
class Rig:
    explorer: wf.WavefrontFrontierExplorer
    goals: list[PoseStamped]
    frames: MagicMock
    runs: list[wf._ExplorationRun]


def is_cancel(goal: PoseStamped) -> bool:
    return all(math.isnan(v) for v in (goal.x, goal.y, goal.z))


def released_movement(frames: MagicMock) -> bool:
    return bool(frames.call_args.args[0]["method"] == TOOL_STREAM_STOPPED_METHOD)


def stop_promptly(explorer: wf.WavefrontFrontierExplorer) -> None:
    with ThreadPoolExecutor(1) as pool:
        assert pool.submit(explorer.stop_exploration).result(timeout=STOP_DEADLINE)


@pytest.fixture
def rig(mocker: MockerFixture) -> Iterator[Rig]:
    explorer = wf.WavefrontFrontierExplorer(rpc_transport=MockRPC, num_no_gain_attempts=1)
    goals: list[PoseStamped] = []
    explorer.goal_request.subscribe(goals.append)
    frames = mocker.patch("dimos.agents.mcp.tool_stream.make_transport").return_value.publish
    runs = mocker.spy(wf, "_ExplorationRun").spy_return_list
    explorer.latest_costmap = OccupancyGrid(grid=np.zeros((20, 20), dtype=np.int8), resolution=0.1)
    explorer.latest_odometry = PoseStamped()
    try:
        yield Rig(explorer, goals, frames, runs)
    finally:
        explorer.stop()
        for run in runs:
            run.thread.join(timeout=TIMEOUT)
            assert not run.thread.is_alive()


def test_stop_during_goal_wait_cancels_at_once(rig: Rig, mocker: MockerFixture) -> None:
    sent = Event()
    rig.explorer.goal_request.subscribe(lambda goal: sent.set())
    mocker.patch.object(rig.explorer, "get_exploration_goal", return_value=Vector3(1, 1, 0))
    rig.explorer.begin_exploration()
    assert sent.wait(TIMEOUT)

    stop_promptly(rig.explorer)

    *before, cancel = rig.goals
    assert [goal.x for goal in before] == [1] and is_cancel(cancel)
    assert released_movement(rig.frames)


def test_stop_during_search_sends_only_the_cancel(rig: Rig, mocker: MockerFixture) -> None:
    searching, cancelled = Event(), Event()
    rig.explorer.goal_request.subscribe(lambda goal: cancelled.set() if is_cancel(goal) else None)

    def search(*args: object) -> Vector3:
        searching.set()
        cancelled.wait(TIMEOUT)
        return Vector3(1, 1, 0)

    mocker.patch.object(rig.explorer, "get_exploration_goal", side_effect=search)
    rig.explorer.begin_exploration()
    try:
        assert searching.wait(TIMEOUT)
        stop_promptly(rig.explorer)
    finally:
        cancelled.set()

    assert len(rig.goals) == 1 and is_cancel(rig.goals[0])
    assert released_movement(rig.frames)


def test_stop_skips_the_goal_for_subscribers_after_a_blocked_one(
    rig: Rig, mocker: MockerFixture
) -> None:
    holding, cancelled = Event(), Event()
    later: list[PoseStamped] = []

    def hold_goal(goal: PoseStamped) -> None:
        if is_cancel(goal):
            cancelled.set()
        else:
            holding.set()
            cancelled.wait(TIMEOUT)

    rig.explorer.goal_request.subscribe(hold_goal)
    rig.explorer.goal_request.subscribe(later.append)
    mocker.patch.object(rig.explorer, "get_exploration_goal", return_value=Vector3(1, 1, 0))
    rig.explorer.begin_exploration()
    try:
        assert holding.wait(TIMEOUT)
        stop_promptly(rig.explorer)
    finally:
        cancelled.set()

    assert len(later) == 1 and is_cancel(later[0])
    assert released_movement(rig.frames)


def test_subscriber_holding_the_cancel_does_not_block_restart(
    rig: Rig, mocker: MockerFixture
) -> None:
    holding, release = Event(), Event()

    def hold_cancel(goal: PoseStamped) -> None:
        if is_cancel(goal):
            holding.set()
            release.wait(TIMEOUT)

    rig.explorer.goal_request.subscribe(hold_cancel)
    mocker.patch.object(rig.explorer, "get_exploration_goal", return_value=None)
    rig.explorer.begin_exploration()
    with ThreadPoolExecutor(2) as pool:
        stopping = pool.submit(rig.explorer.stop_exploration)
        try:
            assert holding.wait(TIMEOUT)
            restart = pool.submit(rig.explorer.begin_exploration)
            assert "Started" in restart.result(timeout=STOP_DEADLINE)
        finally:
            release.set()
        assert stopping.result(timeout=TIMEOUT)
    assert rig.explorer.is_exploration_active()


@pytest.mark.parametrize(
    ("method", "old_result"),
    [("get_exploration_goal", Vector3(1, 1, 0)), ("_information_exhausted", True)],
)
def test_old_run_cannot_affect_restarted_run(
    rig: Rig, mocker: MockerFixture, method: str, old_result: object
) -> None:
    blocked, resume, replacement_sent = Event(), Event(), Event()
    rig.explorer.goal_request.subscribe(
        lambda goal: replacement_sent.set() if goal.x == 2 else None
    )
    mocker.patch.object(rig.explorer, "get_exploration_goal", return_value=Vector3(2, 2, 0))
    after_first_call = getattr(rig.explorer, method)

    def block_first_call(*args: object) -> object:
        if blocked.is_set():
            return after_first_call(*args)
        blocked.set()
        resume.wait(TIMEOUT)
        return old_result

    mocker.patch.object(rig.explorer, method, side_effect=block_first_call)
    mocker.patch.object(wf, "DEFAULT_THREAD_JOIN_TIMEOUT", 0)
    rig.explorer.begin_exploration()
    try:
        assert blocked.wait(TIMEOUT)
        assert "cancelled" in rig.explorer.end_exploration()
        assert released_movement(rig.frames)
        rig.frames.reset_mock()
        rig.explorer.begin_exploration()
        assert replacement_sent.wait(TIMEOUT)
    finally:
        resume.set()
    old = rig.runs[0].thread
    old.join(timeout=TIMEOUT)

    assert not old.is_alive() and rig.explorer.is_exploration_active()
    assert is_cancel(rig.goals[0]) and [goal.x for goal in rig.goals[1:]] == [2]
    rig.frames.assert_not_called()
    rig.explorer.end_exploration()
    assert released_movement(rig.frames)


def test_run_without_new_information_ends_itself_and_releases_movement(
    rig: Rig, mocker: MockerFixture
) -> None:
    rig.explorer.explored_goals.extend([Vector3(1, 1, 0)] * (wf.GAIN_CHECK_MIN_GOALS + 1))
    mocker.patch.object(rig.explorer, "last_costmap", rig.explorer.latest_costmap)

    rig.explorer.begin_exploration()
    rig.runs[0].thread.join(timeout=TIMEOUT)

    assert not rig.explorer.is_exploration_active()
    assert len(rig.goals) == 1 and is_cancel(rig.goals[0])
    assert released_movement(rig.frames)


def test_restart_before_end_returns_keeps_movement_hold(rig: Rig, mocker: MockerFixture) -> None:
    mocker.patch.object(rig.explorer, "get_exploration_goal", return_value=Vector3(1, 1, 0))
    rig.explorer.begin_exploration()
    stop = rig.explorer.stop_exploration

    def stop_and_restart() -> bool:
        stopped = stop()
        assert released_movement(rig.frames)
        rig.frames.reset_mock()
        rig.explorer.begin_exploration()
        return stopped

    restarting_stop = mocker.patch.object(
        rig.explorer, "stop_exploration", side_effect=stop_and_restart
    )
    rig.explorer.end_exploration()

    assert rig.explorer.is_exploration_active()
    rig.frames.assert_not_called()
    mocker.stop(restarting_stop)
    rig.explorer.end_exploration()
    assert released_movement(rig.frames)


def test_stop_before_first_position_sends_nothing(rig: Rig) -> None:
    rig.explorer.latest_odometry = None
    assert rig.explorer.explore()
    assert rig.explorer.stop_exploration()
    assert not rig.goals
