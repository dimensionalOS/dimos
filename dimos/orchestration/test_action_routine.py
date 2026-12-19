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

"""A robot-independent provider whose motion finishes only on measured events."""

from collections.abc import Iterator
import json
from pathlib import Path
import time
from typing import Any
import uuid

import pytest

from dimos.agents.skills.contextual import ContextualSkills
from dimos.control._control_test_helpers import LocalTransport
from dimos.orchestration.action_routine import Routine
from dimos.spec.actions import (
    Action,
    ActionContext,
    ActionObject,
    ActionOffer,
    ActionResult,
    Possession,
)
from dimos.utils.testing.waiting import wait_until

STEPS = [{"verb": "grasp", "target": "part"}, {"verb": "place", "target": "bin"}]


class FixtureArm:
    def __init__(self) -> None:
        self.objects: tuple[ActionObject, ...] = ()
        self.state = "empty"
        self.last: ActionResult | None = None
        self.calls: list[Action] = []
        self.cancels: list[str] = []
        self.blocked: str | None = None
        self.offline = False
        self.possession: Possession | None = None

    def action_context(self) -> ActionContext:
        if self.offline:
            raise RuntimeError("offline")
        return ActionContext(
            revision=f"r{len(self.calls)}",
            frame_id="table",
            source="fixture",
            state=self.state,
            detail="observation",
            current=self.last,
            possession=self.possession,
            objects=self.objects,
            offers=(
                *(
                    ActionOffer(
                        verb="grasp",
                        target=obj.target,
                        label="Pick",
                        object_name=obj.name,
                        requires=("empty",),
                        produces="loaded",
                    )
                    for obj in self.objects
                ),
                *(
                    ActionOffer(
                        verb=verb,
                        target="part",
                        label="Pick",
                        object_name="Part",
                        requires=("empty", "remaining"),
                        produces="loaded",
                    )
                    for verb in ("grasp", "pick")
                ),
                ActionOffer(
                    verb="carry",
                    target="shelf",
                    label="Carry",
                    object_name="Shelf",
                    requires=("loaded",),
                    produces="loaded",
                ),
                ActionOffer(
                    verb="place",
                    target="bin",
                    label="Drop",
                    object_name="Bin",
                    requires=("loaded",),
                    produces="empty",
                    reason=self.blocked,
                ),
                ActionOffer(
                    verb="place",
                    target="shelf",
                    label="Drop",
                    object_name="Shelf",
                    requires=("loaded",),
                    produces="empty",
                    reason=self.blocked,
                ),
            ),
        )

    def start_action(self, action: Action, revision: str) -> ActionResult:
        self.action_context().resolve(action, revision)
        self.calls.append(action)
        self.last = ActionResult(
            id=str(len(self.calls)),
            action=action,
            state="running",
            phase="moving",
            detail="waiting",
        )
        return self.last

    def cancel_action(self, action_id: str) -> ActionResult:
        assert self.last and self.last.id == action_id
        self.cancels.append(action_id)
        self.last = self.last.model_copy(update={"state": "cancelled"})
        return self.last

    def observe(self, success: bool = True) -> None:
        assert self.last
        if success and self.last.action.verb != "carry":
            self.state = "empty" if self.state == "loaded" else "loaded"
        self.last = self.last.model_copy(
            update={"state": "succeeded" if success else "failed", "detail": "measured"}
        )


@pytest.fixture
def stepped(tmp_path: Path) -> Iterator[tuple[ContextualSkills, FixtureArm]]:
    arm = FixtureArm()
    skills = ContextualSkills(routines=tmp_path)
    skills._provider = arm
    for port in [*skills.inputs, *skills.outputs]:
        skills.set_transport(port, LocalTransport())
    try:
        yield skills, arm
    finally:
        skills.stop()


@pytest.fixture
def owner(stepped: tuple[ContextualSkills, FixtureArm]) -> tuple[ContextualSkills, FixtureArm]:
    skills, _ = stepped
    skills.start()
    return stepped


def state(skills: ContextualSkills) -> dict[str, Any]:
    run = skills.interaction_state()["run"]
    assert isinstance(run, dict)
    return run


def test_manipulation_skills_share_provider_and_measured_receipts(
    owner: tuple[ContextualSkills, FixtureArm],
) -> None:
    skills, arm = owner
    with pytest.raises(ValueError, match="requires loaded"):
        skills.carry("shelf", "r0")
    for step, (call, target) in enumerate(
        ((skills.pick, "part"), (skills.carry, "shelf"), (skills.place, "bin"))
    ):
        revision = f"r{step}"
        run = call(target, revision)
        wait_until(lambda: arm.last is not None and arm.last.state == "running", timeout=2)
        assert arm.calls[-1] == Action(verb=call.__name__, target=target)
        assert state(skills)["id"] == run and state(skills)["results"] == []
        arm.observe()
        wait_until(lambda: state(skills)["state"] == "succeeded", timeout=2)
        assert arm.last and state(skills)["results"] == [arm.last.model_dump(mode="json")]
    with pytest.raises(ValueError, match="expired"):
        skills.pick("part", "r0")


def test_order_validation_and_persistence_without_starting(
    owner: tuple[ContextualSkills, FixtureArm], tmp_path: Path
) -> None:
    skills, arm = owner
    with pytest.raises(ValueError, match="Step 2 requires"):
        skills.save_routine("Wrong", [STEPS[0], STEPS[0]])
    with pytest.raises(ValueError, match="unavailable"):
        skills.save_routine("Unknown", [{"verb": "reset", "target": "all"}])
    with pytest.raises(ValueError):
        skills.save_routine("../../wrong", STEPS)
    with pytest.raises(ValueError):
        skills.save_routine("Arbitrary", [dict(STEPS[0], rpc="other.halt")])
    saved = skills.save_routine("Move part", STEPS)
    assert saved == skills.save_routine("Move part", STEPS)
    assert (
        Routine.model_validate_json((tmp_path / f"{saved['id']}.json").read_bytes()).digest
        == saved["id"]
    )
    assert arm.calls == [] and skills.interaction_state()["run"] is None


def test_observed_prefix_rebinds_targets_and_dispatches_suffix_once(
    stepped: tuple[ContextualSkills, FixtureArm], tmp_path: Path
) -> None:
    skills, arm = stepped
    repeat = {"through": 2, "while_state": "remaining"}
    saved = skills.save_routine("Sort", [*STEPS, *STEPS], repeat=repeat)
    key = saved["id"]
    stored = Routine.model_validate_json((tmp_path / f"{key}.json").read_bytes())
    assert stored.digest == key and stored.version == 3
    run = skills.run_routine(key, "r0", ["part", "bin", "part", "shelf"])
    status = skills.step_run(run, observe=False, timeout_s=2.0)
    assert status["repeat"] == repeat
    for dispatch, (step, iteration) in enumerate(
        [(1, 1), (2, 1), (1, 2), (2, 2), (3, 2), (4, 2)], start=1
    ):
        assert (status["step"], status["iteration"]) == (step, iteration)
        assert status["total"] == 4 and status["action_id"] == str(dispatch)
        arm.observe()
        if dispatch == 2:
            arm.state = "remaining"
        status = skills.step_run(run, observe=True, timeout_s=2.0)
    assert status["state"] == "succeeded"
    assert [r["id"] for r in status["results"]] == ["1", "2", "3", "4", "5", "6"]
    assert [a.target for a in arm.calls] == ["part", "bin", "part", "bin", "part", "shelf"]


@pytest.mark.parametrize("event", ["cancel", "stale", "failed"])
def test_repeat_stops_on_cancel_previous_receipt_or_failure(
    stepped: tuple[ContextualSkills, FixtureArm], event: str
) -> None:
    skills, arm = stepped
    saved = skills.save_routine("Repeat", STEPS, repeat={"through": 2, "while_state": "empty"})
    run = skills.run_routine(saved["id"], "r0")
    skills.step_run(run, observe=False, timeout_s=2.0)
    arm.observe()
    previous = arm.last
    skills.step_run(run, observe=True, timeout_s=2.0)
    arm.observe()
    status = skills.step_run(run, observe=True, timeout_s=2.0)
    assert status["step"] == 1 and status["action_id"] == "3"
    if event == "cancel":
        skills.cancel_run(run)
    elif event == "stale":
        arm.last = previous
    else:
        arm.observe(success=False)
    status = skills.step_run(run, observe=event != "cancel", timeout_s=2.0)
    assert status["state"] == ("cancelled" if event == "cancel" else "failed")
    assert [r["id"] for r in status["results"]] == (
        ["1", "2"] if event == "stale" else ["1", "2", "3"]
    )
    assert arm.cancels == (["3"] if event == "cancel" else [])
    assert len(arm.calls) == 3


def test_repeat_requires_existing_prefix_and_admissible_return_state(
    stepped: tuple[ContextualSkills, FixtureArm],
) -> None:
    skills, arm = stepped
    with pytest.raises(ValueError, match="existing step"):
        skills.save_routine("Sort", STEPS, repeat={"through": 3, "while_state": "empty"})
    with pytest.raises(ValueError, match="first action"):
        skills.save_routine("Sort", STEPS, repeat={"through": 2, "while_state": "loaded"})
    with pytest.raises(ValueError, match="collection"):
        skills.save_routine("Sort", STEPS, "tray", repeat={"through": 2, "while_state": "empty"})
    assert not arm.calls and not skills.interaction_state()["routines"]


def test_collection_membership_is_unambiguous() -> None:
    with pytest.raises(ValueError, match="only once"):
        ActionObject(
            target="part",
            name="Part",
            position=(0, 0, 0),
            distance_m=1,
            collections=("tray", "tray"),
        )


def test_collection_rechecks_bindings_then_runs_one_observed_item_at_a_time(
    owner: tuple[ContextualSkills, FixtureArm], tmp_path: Path
) -> None:
    skills, arm = owner
    arm.objects = tuple(
        ActionObject(
            target=name,
            name=name,
            position=(i, 0, 0),
            distance_m=i,
            collections=("tray",),
            destinations={"away": dest},
        )
        for i, (name, dest) in enumerate((("apple", "bin"), ("book", "shelf")))
    )
    steps = [{"verb": "grasp", "target": "item"}, {"verb": "place", "target": "away"}]
    saved = skills.save_routine("Sort tray", steps, "tray")
    key = saved["id"]
    assert saved["steps"] == steps
    stored = Routine.model_validate_json((tmp_path / f"{key}.json").read_bytes())
    assert stored.digest == key and stored.for_each == "tray"
    targets = [step["target"] for step in saved["resolved"]]
    assert targets == ["apple", "bin", "book", "shelf"]
    assert arm.calls == []
    original = arm.objects
    arm.objects = original[1:]
    with pytest.raises(ValueError, match="confirm all"):
        skills.run_routine(key, "r0", targets)
    remaining = skills.interaction_state()["routines"][0]["resolved"]
    assert [step["target"] for step in remaining] == ["book", "shelf"]
    arm.objects = ()
    assert "No matching" in skills.interaction_state()["routines"][0]["reason"]
    assert arm.calls == []
    arm.objects = original
    skills.run_routine(key, "r0", targets)

    def wait_for_call(expected: int) -> None:
        wait_until(lambda: len(arm.calls) == expected, timeout=2)

    for i, target in enumerate(targets, 1):
        wait_for_call(i)
        assert arm.calls[-1].target == target
        arm.observe()
    wait_until(lambda: state(skills)["state"] == "succeeded", timeout=2)
    assert state(skills)["steps"] == saved["resolved"]
    results = state(skills)["results"]
    assert [r["action"] for r in results] == saved["resolved"]
    assert [r["id"] for r in results] == ["1", "2", "3", "4"]
    assert all(r["state"] == "succeeded" and r["detail"] == "measured" for r in results)


def test_invalid_loop_cannot_guess_a_destination_or_leave_the_item_held(
    owner: tuple[ContextualSkills, FixtureArm],
) -> None:
    skills, arm = owner
    arm.objects = (
        ActionObject(
            target="pen", name="Pen", position=(0, 0, 0), distance_m=1, collections=("tray",)
        ),
    )
    pick = {"verb": "grasp", "target": "item"}
    with pytest.raises(ValueError, match="no destination"):
        skills.save_routine("Sort", [pick, {"verb": "place", "target": "bin"}], "tray")
    with pytest.raises(ValueError, match="ready for the next"):
        skills.save_routine("Hold all", [pick], "tray")
    assert not arm.calls and not skills.interaction_state()["routines"]


def test_waits_for_each_observed_success_and_rebinds_targets(
    owner: tuple[ContextualSkills, FixtureArm],
) -> None:
    skills, arm = owner
    key = skills.save_routine("Store", STEPS)["id"]
    with pytest.raises(ValueError, match="target"):
        skills.run_routine(key, "r0", ["part"])
    run = skills.run_routine(key, "r0", ["part", "shelf"])
    wait_until(lambda: len(arm.calls) == 1, timeout=2)
    assert state(skills)["id"] == run
    assert state(skills)["state"] == "running"
    assert state(skills)["action_id"] == "1"
    time.sleep(0.2)
    assert len(arm.calls) == 1
    arm.observe()
    wait_until(lambda: len(arm.calls) == 2, timeout=2)
    assert arm.calls[-1] == Action(verb="place", target="shelf")
    assert state(skills)["action_id"] == "2"
    arm.observe()
    wait_until(lambda: state(skills)["state"] == "succeeded", timeout=2)
    assert state(skills)["action_id"] == "2"
    assert not arm.cancels


@pytest.mark.parametrize("reason", ["unavailable", "failed", "cancel"])
def test_failed_precondition_outcome_or_cancel_stops_chain(
    owner: tuple[ContextualSkills, FixtureArm], reason: str
) -> None:
    skills, arm = owner
    key = skills.save_routine("Store", STEPS)["id"]
    run = skills.run_routine(key, "r0")
    wait_until(lambda: len(arm.calls) == 1, timeout=2)
    if reason == "cancel":
        with pytest.raises(ValueError, match="Run ID"):
            skills.cancel_run("old")
        skills.cancel_run(run)
    else:
        if reason == "unavailable":
            arm.blocked = "bin occupied"
        arm.observe(success=reason != "failed")
    wait_until(lambda: state(skills)["state"] != "running", timeout=2)
    assert state(skills)["state"] == ("cancelled" if reason == "cancel" else "failed")
    assert len(arm.calls) == 1
    assert arm.cancels == (["1"] if reason == "cancel" else [])
    run_state = state(skills)
    assert len(run_state["results"]) == 1
    assert run_state["results"][0]["id"] == "1"
    if reason == "unavailable":
        assert "bin occupied" in state(skills)["detail"]
        assert run_state["step"] == 2 and run_state["action_id"] is None
        assert run_state["results"][0]["state"] == "succeeded"
    else:
        assert run_state["results"][0]["state"] == run_state["state"]


def test_a_matching_receipt_id_cannot_confirm_a_different_action(
    owner: tuple[ContextualSkills, FixtureArm],
) -> None:
    skills, arm = owner
    key = skills.save_routine("Store", STEPS)["id"]
    skills.run_routine(key, "r0")
    wait_until(lambda: arm.last is not None, timeout=2)
    assert arm.last
    arm.last = arm.last.model_copy(
        update={"action": Action(verb="grasp", target="different"), "state": "succeeded"}
    )
    wait_until(lambda: state(skills)["state"] == "failed", timeout=2)
    assert len(arm.calls) == 1
    assert state(skills)["results"] == []


def test_old_cancel_and_stale_trigger_cannot_take_over_next_run(
    owner: tuple[ContextualSkills, FixtureArm],
) -> None:
    skills, arm = owner
    first = skills.run_action("grasp", "part", "r0")
    wait_until(lambda: len(arm.calls) == 1, timeout=2)
    arm.observe()
    wait_until(lambda: state(skills)["state"] == "succeeded", timeout=2)
    with pytest.raises(ValueError, match="expired"):
        skills.run_action("place", "bin", "r0")
    second = skills.run_action("place", "bin", "r1")
    assert second != first
    wait_until(lambda: len(arm.calls) == 2, timeout=2)
    with pytest.raises(ValueError, match="Run ID"):
        skills.cancel_run(first)
    assert arm.cancels == []
    skills.cancel_run(second)
    wait_until(lambda: state(skills)["state"] == "cancelled", timeout=2)
    assert arm.cancels == ["2"]


def test_public_menu_is_passive_and_loss_of_observation_cancels_pending(
    owner: tuple[ContextualSkills, FixtureArm],
) -> None:
    skills, arm = owner
    messages: list[dict[str, Any]] = []
    dispose = skills.action_menu.subscribe(lambda msg: messages.append(json.loads(msg.data)))
    try:
        wait_until(lambda: bool(messages), timeout=2)
        current = messages[-1].copy()
        assert 0 < current.pop("menu_time_ms") <= time.monotonic_ns() // 1_000_000
        assert current == skills.interaction_state()
        assert arm.calls == []
        skills.run_action("grasp", "part", "r0")
        wait_until(lambda: len(arm.calls) == 1, timeout=2)
        arm.offline = True
        wait_until(lambda: bool(arm.cancels) and "error" in messages[-1], timeout=2)
        assert arm.cancels == ["1"]
        arm.offline = False
        wait_until(lambda: state(skills)["state"] == "failed", timeout=2)
        assert "offline" in state(skills)["detail"]
    finally:
        dispose()


def test_late_press_expires_for_both_live_actions_and_saved_routines(
    owner: tuple[ContextualSkills, FixtureArm],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    skills, arm = owner
    saved = skills.save_routine("Move part", STEPS)
    press = str(uuid.uuid4())
    monkeypatch.setattr("dimos.agents.skills.contextual._menu_clock_ms", lambda: 10_000)
    for stamp in (8_799, 10_001):
        with pytest.raises(ValueError, match="expired before dispatch"):
            skills.run_action("grasp", "part", "r0", request_id=press, menu_time_ms=stamp)
        with pytest.raises(ValueError, match="expired before dispatch"):
            skills.run_routine(saved["id"], "r0", request_id=press, menu_time_ms=stamp)
    with pytest.raises(ValueError, match="together"):
        skills.run_action("grasp", "part", "r0", request_id=press)
    with pytest.raises(ValueError, match="together"):
        skills.run_action("grasp", "part", "r0", menu_time_ms=10_000)
    assert arm.calls == [] and skills.interaction_state()["run"] is None


def test_expiry_between_acceptance_and_first_dispatch_never_reaches_provider(
    owner: tuple[ContextualSkills, FixtureArm],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    skills, arm = owner
    timestamp = 10_000
    monkeypatch.setattr("dimos.agents.skills.contextual._menu_clock_ms", lambda: timestamp)
    launch = skills._start_engine

    def delayed(checked: Any) -> None:
        nonlocal timestamp
        timestamp += 5_000
        launch(checked)

    monkeypatch.setattr(skills, "_start_engine", delayed)
    press = str(uuid.uuid4())
    run_id = skills.run_action("grasp", "part", "r0", request_id=press, menu_time_ms=timestamp)
    wait_until(lambda: state(skills)["state"] == "failed", timeout=2)
    result = state(skills)
    assert result["id"] == run_id and result["request_id"] == press
    assert "expired before dispatch" in result["detail"]
    assert arm.calls == []


def test_accepted_routine_echoes_the_press_and_rechecks_later_steps_normally(
    owner: tuple[ContextualSkills, FixtureArm],
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    skills, arm = owner
    saved = skills.save_routine("Move part", STEPS)
    stamp = 10_000
    monkeypatch.setattr("dimos.agents.skills.contextual._menu_clock_ms", lambda: stamp)
    press = str(uuid.uuid4())
    run = skills.run_routine(saved["id"], "r0", request_id=press, menu_time_ms=stamp)
    wait_until(lambda: len(arm.calls) == 1, timeout=2)
    stamp += 20_000
    arm.observe()
    wait_until(lambda: len(arm.calls) == 2, timeout=2)
    arm.observe()
    wait_until(lambda: state(skills)["state"] == "succeeded", timeout=2)
    assert state(skills)["request_id"] == press
    assert state(skills)["id"] == run != press


def test_contact_loss_stops_place_without_overwriting_pickup(
    owner: tuple[ContextualSkills, FixtureArm],
) -> None:
    skills, arm = owner
    key = skills.save_routine("Store", STEPS)["id"]
    skills.run_routine(key, "r0")
    wait_until(lambda: len(arm.calls) == 1, timeout=2)
    assert arm.last
    pickup = arm.last.model_copy(update={"state": "succeeded", "detail": "Verified lift"})
    # The pickup and a subsequent slip can both occur between two polls.
    arm.state = "empty"
    arm.blocked = "Opposing grip 0 N below 3 N"
    arm.possession = Possession(
        pickup=pickup,
        acquired_at=0.1,
        observed_at=0.15,
        state="lost",
        gripper="left",
        method="pinch",
        detail=arm.blocked,
        grip_n=0,
    )
    arm.last = pickup
    wait_until(lambda: state(skills)["state"] == "failed", timeout=2)
    report = state(skills)
    assert report["results"] == [pickup.model_dump(mode="json")]
    assert report["step"] == 2 and arm.blocked in report["detail"]
    assert arm.calls == [pickup.action] and not arm.cancels
    assert skills.interaction_state()["context"]["possession"]["state"] == "lost"


@pytest.mark.parametrize("event", ["success", "failure", "offline", "cancel", "replaced"])
def test_local_steps_require_receipts_before_advancing(tmp_path: Path, event: str) -> None:
    arm = FixtureArm()
    skills = ContextualSkills(routines=tmp_path)
    skills._provider = arm
    for port in [*skills.inputs, *skills.outputs]:
        skills.set_transport(port, LocalTransport())
    try:
        # Exactly as in a local stepped evaluator, leave main() and its wall timer off.
        key = skills.save_routine("Store", STEPS)["id"]
        run = skills.run_routine(key, "r0")
        status = skills.step_run(run, observe=False, timeout_s=2.0)
        assert status["action_id"] == "1"
        assert not status["results"]
        assert len(arm.calls) == 1
        with pytest.raises(ValueError, match="Run ID"):
            skills.step_run("stale", observe=True, timeout_s=2.0)
        assert skills.step_run(run, observe=True, timeout_s=2.0)["state"] == "running"
        assert len(arm.calls) == 1

        if event == "offline":
            arm.offline = True
        elif event == "cancel":
            skills.cancel_run(run)
        elif event == "replaced":
            assert arm.last
            arm.last = arm.last.model_copy(update={"id": "other", "state": "succeeded"})
        else:
            arm.observe(success=event == "success")
        status = skills.step_run(run, observe=event != "cancel", timeout_s=2.0)
        if event == "success":
            assert status["state"] == "running"
            assert status["action_id"] == "2"
            assert [item["id"] for item in status["results"]] == ["1"]
            assert len(arm.calls) == 2
            arm.observe()
            status = skills.step_run(run, observe=True, timeout_s=2.0)
            assert status["state"] == "succeeded"
            assert [item["id"] for item in status["results"]] == ["1", "2"]
        else:
            assert status["state"] == ("cancelled" if event == "cancel" else "failed")
            assert len(arm.calls) == 1
        assert arm.cancels == (["1"] if event in ("cancel", "offline") else [])
        assert skills.step_run(run, observe=True, timeout_s=2.0) == status
    finally:
        skills.stop()


def test_stepping_cannot_compete_with_live_observer(
    owner: tuple[ContextualSkills, FixtureArm],
) -> None:
    skills, _ = owner
    with pytest.raises(RuntimeError, match="live action observer"):
        skills.step_run("unused", observe=True, timeout_s=2.0)
