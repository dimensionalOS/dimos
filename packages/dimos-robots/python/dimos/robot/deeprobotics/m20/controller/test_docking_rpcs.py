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

"""dock() / undock() block and raise on the controller's charger state (the fake reports its scripted states as the command is sent)."""

from collections.abc import Callable
from concurrent.futures import Future, ThreadPoolExecutor
import itertools
import json
import math
from pathlib import Path
from typing import Any

import pytest

from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.msgs.std_msgs.String import String
from dimos.orchestration.checks import check
from dimos.orchestration.engine import (
    Call,
    QueueItem,
    ReturnItem,
    SendCancel,
    SendStart,
    StreamItem,
    start,
    step,
)
from dimos.orchestration.loader import load_and_check
from dimos.robot.deeprobotics.m20.controller.module import (
    CHARGE_CHARGING,
    CHARGE_ENTERING,
    CHARGE_ERROR,
    CHARGE_EXITING,
    CHARGE_IDLE,
    CHARGE_ON_DOCK,
    M20ControllerApi,
    dock_failure,
)
from dimos.robot.deeprobotics.m20.controller.service import M20ControllerClientConfig


class FakeController(M20ControllerApi, Module):
    """The ports in memory; `on_dock_cmd` scripts the charger states the controller would report."""

    config: M20ControllerClientConfig

    @rpc
    def start(self) -> None:
        self.watchers: dict[str, list[Callable[[Any], None]]] = {}
        self.sent: list[tuple[str, Any]] = []
        self.goals: list[Any] = []
        self.on_dock_cmd: Callable[[str], list[int]] = lambda _: []
        super().start()
        self.goal.publish = self.goals.append  # type: ignore[method-assign]

    def _can_sequence(self, what: str) -> bool:
        return True

    def _send(self, port: str, msg: Any) -> None:
        self.sent.append((port, msg))
        if port == "dock_cmd":
            for state in self.on_dock_cmd(msg.data):
                self.report(state)

    def _watch(self, port: str, callback: Callable[[Any], None]) -> Callable[[], None]:
        self.watchers.setdefault(port, []).append(callback)
        return lambda: None

    def report(self, charger: int, state: str = "RlControl") -> None:
        for cb in self.watchers.get("controller_report", []):
            cb(String(json.dumps({"state": state, "charger_state": charger, "gait": "0x3003"})))

    def report_dock_state(self, **state: Any) -> None:
        for cb in self.watchers.get("dock_state", []):
            cb(String(json.dumps(state)))


# charge_manager's error codes the controller's docking leaves sticky (dock/docking.rs)
OBSTACLE_TIMEOUT = 0x1009
EXIT_PILE_TIMEOUT = 0x100A
STAND_UP_FAILED = 0x1006
CONTROLLER_FAULT = 0x10F0


class ChargeManager:
    """dock_cmd answered as the Rust docking does: the first sequence fails into the error state,
    where a dock is refused and a cancel goes idle; later docks charge."""

    def __init__(self, fake: FakeController, code: int, state_after: str = "RlControl") -> None:
        self.fake, self.failure, self.state_after = fake, code, state_after
        self.error: int | None = None

    def __call__(self, cmd: str) -> list[int]:
        if self.error is not None:
            if cmd == "cancel":
                self.error = None
                self.fake.report_dock_state(error=False, result="idle again")
                self.fake.report(CHARGE_IDLE, self.state_after)
            return []
        if cmd == "dock" and self.failure != STAND_UP_FAILED:
            if self.failure is None:
                return [CHARGE_ENTERING, CHARGE_CHARGING]
            self.fake.report(CHARGE_ENTERING)
            self._fail()
        elif cmd == "undock" and self.failure == STAND_UP_FAILED:
            self.fake.report(CHARGE_EXITING)
            self._fail()
        return []

    def _fail(self) -> None:
        self.error, self.failure = self.failure, None
        self.fake.report_dock_state(error=True, result="failed", error_code=self.error)
        self.fake.report(CHARGE_ERROR, self.state_after)


@pytest.fixture
def undock_timeout_s() -> float:
    return 3.0


@pytest.fixture
def fake(mocker, undock_timeout_s: float):
    # reports never go stale, so a slow machine can't turn the last one into "not reporting"
    with FakeController(
        dock_settle_s=0.0,
        dock_start_timeout_s=1.0,
        undock_timeout_s=undock_timeout_s,
        report_max_age_s=math.inf,
    ) as f:
        f.start()
        mocker.patch.object(FakeController, "standup", return_value=True)
        yield f


def test_dock_returns_once_charging_and_cancels_the_goal(fake) -> None:
    fake.report(0)
    fake.on_dock_cmd = lambda cmd: [1, 1, 2] if cmd == "dock" else []
    fake.dock()
    assert ("dock_cmd", "dock") in [(p, m.data) for p, m in fake.sent]
    assert len(fake.goals) == 1


def test_a_dock_that_returns_to_idle_raises_and_resumes_navigation(fake) -> None:
    fake.report(0)
    fake.on_dock_cmd = lambda cmd: [1, 0] if cmd == "dock" else []
    # the real standup() refuses while a dock job is under way
    fake.standup.side_effect = lambda: not fake._charge_busy()
    with pytest.raises(RuntimeError, match="returned to idle.*standing ready to navigate"):
        fake.dock()


def test_dock_is_refused_unless_idle_and_standing(fake) -> None:
    with pytest.raises(RuntimeError, match="not reporting its charge status"):
        fake.dock()
    fake.report(2)
    with pytest.raises(RuntimeError, match="charge status is charging"):
        fake.dock()
    fake.report(0, state="Passive")
    with pytest.raises(RuntimeError, match="not standing"):
        fake.dock()


def test_undock_waits_until_idle_then_stands(fake) -> None:
    fake.report(2)
    fake.on_dock_cmd = lambda cmd: [3, 3, 3, 3, 3, 0] if cmd == "undock" else []
    # the real standup() refuses while an undock job is under way
    fake.standup.side_effect = lambda: not fake._charge_busy()
    fake.undock()
    assert ("dock_cmd", "undock") in [(p, m.data) for p, m in fake.sent]
    FakeController.standup.assert_called_once()  # type: ignore[attr-defined]


def test_undock_off_the_dock_returns_at_once(fake) -> None:
    fake.report(0)
    fake.undock()
    assert fake.sent == []


def test_velocity_while_on_the_dock_cancels_the_goal(fake) -> None:
    fake.report(2)
    for cb in fake.watchers["cmd_vel"]:
        cb(None)
        cb(None)
    assert len(fake.goals) == 1


def test_stop_movement_cancels_a_dock_under_way(fake) -> None:
    fake.report(1)
    fake.stop_movement()
    assert [(p, m.data) for p, m in fake.sent] == [("dock_cmd", "undock")]


def test_stop_movement_off_the_dock_is_a_zero_velocity(fake) -> None:
    fake.report(0)
    fake.stop_movement()
    assert [p for p, _ in fake.sent] == ["cmd_vel"]


def test_undock_from_the_nochargeplug_error_leaves_the_dock(fake) -> None:
    fake.report(4)
    fake.on_dock_cmd = lambda cmd: [3, 3, 0] if cmd == "undock" else []
    fake.undock()
    assert ("dock_cmd", "undock") in [(p, m.data) for p, m in fake.sent]
    FakeController.standup.assert_called_once()  # type: ignore[attr-defined]


def _dock_cmds(fake: FakeController) -> list[str]:
    return [message.data for port, message in fake.sent if port == "dock_cmd"]


@pytest.mark.parametrize("code", [OBSTACLE_TIMEOUT, EXIT_PILE_TIMEOUT])
def test_a_dock_after_a_dock_that_failed_into_the_error_state_runs(fake, code: int) -> None:
    fake.report(CHARGE_IDLE)
    fake.on_dock_cmd = ChargeManager(fake, code)
    with pytest.raises(RuntimeError, match="charging error.*standing ready to navigate"):
        fake.dock()
    fake.dock()
    assert _dock_cmds(fake) == ["dock", "cancel", "dock"]


def test_a_dock_after_an_undock_that_failed_into_the_error_state_runs(fake) -> None:
    fake.report(CHARGE_CHARGING)
    fake.on_dock_cmd = ChargeManager(fake, STAND_UP_FAILED)
    with pytest.raises(RuntimeError, match="Undocking failed"):
        fake.undock()
    fake.dock()
    assert _dock_cmds(fake) == ["undock", "cancel", "dock"]


def test_a_dock_after_a_controller_fault_runs_once_the_robot_stands(fake) -> None:
    fake.report(CHARGE_IDLE)
    fake.on_dock_cmd = manager = ChargeManager(fake, CONTROLLER_FAULT, state_after="Passive")
    with pytest.raises(RuntimeError, match="charging error"):
        fake.dock()
    # a fault leaves the error alone: no stand-up of a faulted robot
    with pytest.raises(RuntimeError, match="charge status is error and the robot is not standing"):
        fake.dock()
    manager.state_after = "RlControl"
    fake.report(CHARGE_ERROR)
    fake.dock()
    assert _dock_cmds(fake) == ["dock", "cancel", "dock"]


def test_a_stop_while_the_error_clears_cancels_the_dock(fake) -> None:
    fake.report(CHARGE_ERROR)
    stopped: list[bool] = []

    def stop_once(cmd: str) -> list[int]:
        # the operator stops before the robot reports idle
        if cmd == "cancel" and not stopped:
            stopped.append(True)
            fake.stop_movement()
        return []

    fake.on_dock_cmd = stop_once
    with pytest.raises(RuntimeError, match="cancelled before it started"):
        fake.dock()
    assert _dock_cmds(fake) == ["cancel", "cancel"]


def _notify(fake: FakeController) -> None:
    with fake._status_changed:
        fake._status_changed.notify_all()


# the undock waits for the idle with no limit; the dock's wait for it ends at once, as the undock took the dock over
@pytest.mark.parametrize("undock_timeout_s", [math.inf])
def test_an_undock_while_a_dock_clears_the_error_waits_for_idle(fake) -> None:
    fake.report(CHARGE_ERROR)
    with ThreadPoolExecutor(2) as pool:
        undocks: list[Future[None]] = []

        def undock_on_stop(cmd: str) -> list[int]:
            # the undock arrives after the stop is sent; the charger goes idle once it took the dock over
            undocks.append(pool.submit(fake.undock))
            undocks[0].add_done_callback(lambda _: _notify(fake))
            with fake._status_changed:
                fake._status_changed.wait_for(
                    lambda: fake._charge_job != "dock" or undocks[0].done()
                )
            return [CHARGE_IDLE]

        fake.on_dock_cmd = undock_on_stop
        with pytest.raises(RuntimeError, match="cancelled before it started"):
            pool.submit(fake.dock).result()
        undocks[0].result()
    assert _dock_cmds(fake) == ["cancel"]


PATROL = Path(__file__).parents[1] / "blueprints" / "m20_patrol.toml"


def test_the_patrol_docks_after_a_dock_fails_into_the_error_state(fake) -> None:
    fake.report(CHARGE_IDLE)
    fake.on_dock_cmd = ChargeManager(fake, OBSTACLE_TIMEOUT)
    stamps = itertools.count(1)
    docks: list[str] = []

    def answer(call: Call) -> list[QueueItem]:
        if call.rpc == "PremapModule.location":
            return [ReturnItem(call, {"name": call.args["name"]})]
        if call.rpc == "MLSPlannerNative.go_to":
            stamp = next(stamps)
            reached = {"nav_state": 3, "nav_stamp": stamp}
            return [ReturnItem(call, stamp), StreamItem("MLSPlannerNative.nav_status", reached)]
        assert call.rpc == "M20.dock"
        try:
            fake.dock()
        except RuntimeError:
            docks.append("failed")
            return [ReturnItem(call, raised=True)]
        docks.append("charging")
        return [ReturnItem(call)]

    checked = check(load_and_check(PATROL))
    runtime, effects = start(checked, 0.0)
    queue: list[QueueItem] = [
        StreamItem("M20.battery", {"battery": 0.3, "power": 2}),
        StreamItem("Orchestrator.orchestrator_request", {"request": "patrol"}),
    ]
    # until it charges, or gives up on the charger and patrols on
    while "TopUp" not in runtime.active and not (docks and "Charging" not in runtime.active):
        for effect in effects:
            if isinstance(effect, SendStart):
                queue += answer(effect.call)
            elif isinstance(effect, SendCancel):
                queue.append(ReturnItem(effect.call))
        runtime, effects = step(checked, runtime, queue.pop(0), 1.0)
    assert docks == ["failed", "charging"]
    assert _dock_cmds(fake) == ["dock", "cancel", "dock"]


@pytest.mark.parametrize(
    "status,entered,elapsed_s,expected",
    [
        (CHARGE_CHARGING, True, 150.0, None),
        (CHARGE_ERROR, True, 1.0, "the robot reported a charging error"),
        (CHARGE_EXITING, True, 1.0, "the robot gave up and is backing off the dock"),
        (CHARGE_IDLE, True, 1.0, "the robot stopped docking and returned to idle"),
        (CHARGE_IDLE, False, 1.0, None),
        (CHARGE_IDLE, False, 5.0, "the robot did not accept the dock command"),
        (CHARGE_ENTERING, True, 149.0, None),
        (CHARGE_ENTERING, True, 150.0, "timed out after 150 s"),
        (CHARGE_ON_DOCK, True, 149.0, None),
        (CHARGE_ON_DOCK, True, 150.0, "the robot is on the dock but not charging"),
    ],
)
def test_dock_failure(status: int, entered: bool, elapsed_s: float, expected: str | None) -> None:
    assert (
        dock_failure(status, entered, elapsed_s, start_timeout_s=5.0, dock_timeout_s=150.0)
        == expected
    )
