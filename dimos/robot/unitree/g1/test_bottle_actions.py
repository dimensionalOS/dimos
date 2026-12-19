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


"""Bottle-only skills share the measured grasp, inventory and stop contract."""

from collections.abc import Iterator
from contextlib import nullcontext
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest
from pytest_mock import MockerFixture

from dimos.autoresearch.artifact import digest
from dimos.orchestration.action_routine import Routine
from dimos.perception.localize.pump_bottles import PumpInventory
from dimos.robot.unitree.g1 import packing_control, packing_skills
from dimos.robot.unitree.g1.manipulation import ProgramExecution
from dimos.robot.unitree.g1.motion_reference import KeypointPoses, SparseReference
from dimos.robot.unitree.g1.packing import PackingFeedback, PackingProgram, PackingRecovery
from dimos.robot.unitree.g1.packing_actions import PackingActions
from dimos.robot.unitree.g1.packing_skills import G1PackingSkills
from dimos.robot.unitree.g1.pickup_policy import PickupRequest
from dimos.robot.unitree.g1.test_packing import (
    CARRY,
    DELIVER,
    LOAD,
    LOOSE,
    PACKED,
    PICK_BOTTLE,
    PICK_TOTE,
    PLACE_BOTTLE,
    PLACE_TOTE,
    POLICY,
    RECOVER,
    SITE,
    _hands,
    _relocated,
    motor,
    observed,
    standing,
)
from dimos.robot.unitree.g1.test_packing_runtime import _state
from dimos.robot.unitree.g1.test_pickup_worker import _MemoryRPC
from dimos.spec.actions import Action


def _view(t: float, count: int, *, placed: bool = False) -> PumpInventory:
    packed = (*PACKED[:count], (-0.44, -0.076)) if placed else PACKED[:count]
    return replace(observed(t), packed=packed, loose=() if placed else LOOSE)


@pytest.fixture
def skills(tmp_path: Path, mocker: MockerFixture) -> Iterator[G1PackingSkills]:
    selected = tmp_path / "candidate.zip"
    selected.write_bytes(b"selected candidate")
    site = tmp_path / "site.json"
    site.write_text(SITE.model_dump_json())
    mocker.patch.object(
        packing_skills, "open_packing_candidate", return_value=nullcontext((POLICY, tmp_path))
    )
    instance = G1PackingSkills(
        site_file=site,
        packing_bundle=selected,
        packing_sha256=digest(selected),
        bottle_only=True,
        rpc_transport=_MemoryRPC,
    )
    try:
        yield instance
    finally:
        instance.stop()


def test_bottle_provider_offers_only_handling_and_recovery(
    skills: G1PackingSkills, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(packing_control, "time", SimpleNamespace(perf_counter=lambda: 10.13))
    skills._reference.observe(_state())
    for t in (10.0, 10.12):
        skills._feedback.count(t, _view(t, 0))

    menu = skills.action_context()
    assert [(a.verb, a.target) for a in menu.offers] == [
        (a.verb, a.target) for a in (LOAD, PICK_BOTTLE, PLACE_BOTTLE)
    ]
    Routine(name="Load", steps=(PICK_BOTTLE, PLACE_BOTTLE)).compile(menu)
    with pytest.raises(ValueError, match="Step 2 is unavailable"):
        Routine(name="Deliver", steps=(LOAD, DELIVER)).compile(menu)
    started = skills.start_action(PICK_BOTTLE, menu.revision)
    assert started.state == "running"
    assert skills.cancel_action(started.id).state == "cancelled"
    _hands(skills._feedback, 10.13)
    stopped = skills.action_context()
    stopped.resolve(RECOVER, stopped.revision)
    assert not any(a.verb == "carry" for a in stopped.offers)
    skills._reference.observe(replace(_state(), blocking_reason="Emergency stop"))
    with pytest.raises(ValueError, match="Emergency stop"):
        skills.start_action(RECOVER, stopped.revision)


@pytest.mark.parametrize("action", (PICK_TOTE, CARRY, PLACE_TOTE, DELIVER))
def test_full_tote_cannot_enable_transport_in_bottle_mode(action: Action) -> None:
    inputs = PackingFeedback(SITE, bottle_only=True)
    for t in (10.0, 10.12):
        inputs.count(t, observed(t, full=True))
    owner = PackingActions(POLICY, "1" * 64, inputs)
    menu = owner.context(10.13, None, standing())
    with pytest.raises(ValueError, match="unavailable"):
        menu.resolve(action, menu.revision)
    with pytest.raises(ValueError, match="unavailable"):
        owner.prepare(action, 10.13, standing())


def _follow(run: ProgramExecution, pose: KeypointPoses, after: PumpInventory) -> float:
    """Follow reference targets and supply hand and post-release inventory measurements."""
    program = run.program
    assert isinstance(program, PackingProgram)
    now = run.last_tick or run.started_at
    while run.running and not program.waiting:
        now += 0.05
        stamp = now - 0.017
        shaft, effort = (5.4, 0.0) if program.opening else (2.64, -0.31)
        side = ("left", "right")[program.hand]
        program.feedback.hand(program.hand, stamp, motor(stamp, side, shaft, effort))
        if program.needs_camera:
            view = replace(after, container=observed(now).container)
            program.feedback.count(now, view)
        update = run.advance(now, pose)
        if update:
            pose.positions[[4, 5, 1]] = update.target.positions
            pose.orientations[[4, 5, 1]] = update.target.orientations
    return now


@pytest.mark.parametrize("count", (0, 2, 5))
@pytest.mark.parametrize("first", (LOAD, PICK_BOTTLE))
def test_single_bottle_uses_initial_count_and_can_be_repeated(count: int, first: Action) -> None:
    inputs = PackingFeedback(SITE, bottle_only=True)
    for t in (10.0, 10.12):
        inputs.count(t, _view(t, count))
    owner = PackingActions(POLICY, "1" * 64, inputs)
    pose = standing()
    initial = owner.context(10.13, None, pose)
    initial.resolve(first, initial.revision)
    program = owner.prepare(first, 10.13, pose)
    run = ProgramExecution(program, "workspace", 10.13, owner.digest)
    owner.execution = run
    after = _view(0, count, placed=True)
    now = _follow(run, pose, after)
    if first == PICK_BOTTLE:
        picked = owner.context(now, None, pose)
        assert picked.possession and picked.possession.state == "held"
        assert picked.possession.acquired_at == pytest.approx(now - 0.017)
        inputs.hand(1, now, motor(now, "right", 5.4, 0))
        holding = owner.context(now, None, pose)
        assert holding.possession and holding.possession.observed_at == pytest.approx(now - 0.017)
        assert picked.resolve(PLACE_BOTTLE, picked.revision).position == pytest.approx(
            (-0.44, -0.076, 0.757)
        )
        assert owner.prepare(PLACE_BOTTLE, now, pose) is program
        now = _follow(run, pose, after)

    finished = owner.context(now + 1, None, pose)
    assert finished.current and finished.current.state == "succeeded", finished.detail
    assert f"{count} → {count + 1} packed" in finished.detail
    assert finished.state == "loaded"
    assert "restart" not in finished.model_dump_json().lower()
    assert all(offer.reason for offer in finished.offers)
    for t in (now + 1.1, now + 1.22):
        inputs.count(t, _view(t, count))
    ready = owner.context(now + 1.23, None, pose)
    ready.resolve(PICK_BOTTLE, ready.revision)
    assert ready.current == finished.current
    with pytest.raises(ValueError, match="expired"):
        ready.resolve(PICK_BOTTLE, initial.revision)


@pytest.mark.parametrize("packed,loose", [(0, 0), (1, 0), (2, 1), (3, 0)])
def test_wrong_final_count_never_confirms_placement(packed: int, loose: int) -> None:
    inputs = PackingFeedback(SITE, bottle_only=True)
    for t in (10.0, 10.12):
        inputs.count(t, _view(t, 1))
    owner = PackingActions(POLICY, "1" * 64, inputs)
    pose = standing()
    run = ProgramExecution(owner.prepare(LOAD, 10.13, pose), "workspace", 10.13, owner.digest)
    owner.execution = run
    now = _follow(run, pose, replace(_view(0, packed), loose=LOOSE[:loose]))
    result = owner.context(now, None, pose)
    assert result.current and result.current.state == "failed"
    assert "2 packed and 0 loose" in result.detail


def test_reach_still_requires_agreeing_counts_and_an_unoccupied_pocket() -> None:
    inputs = PackingFeedback(SITE, bottle_only=True)
    inputs.count(10, _view(10, 0))
    inputs.count(10.12, _view(10.12, 1))
    with pytest.raises(ValueError, match="two recent views"):
        inputs.stock(10.13, "ready")
    for t in (10.24, 10.36):
        inputs.count(t, replace(_view(t, 0, placed=True), loose=LOOSE))
    with pytest.raises(ValueError, match="vacant insertion pocket"):
        inputs.stock(10.37, "ready")


def test_default_episode_still_requires_five_packed_and_one_loose() -> None:
    inputs = PackingFeedback(SITE)
    for t in (10.0, 10.12):
        inputs.count(t, _view(t, 0))
    with pytest.raises(ValueError, match="5 packed and 1 loose"):
        inputs.stock(10.13, "ready")


@pytest.mark.asyncio
async def test_independent_motor_delivery_tracks_the_selected_shaft(
    skills: G1PackingSkills, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(
        packing_skills, "time", SimpleNamespace(perf_counter=lambda: 100.0, time=lambda: 1000.0)
    )
    await skills.handle_left_motor_state(motor(999.91, "left", 5.4, 0))
    await skills.handle_right_motor_state(motor(999.96, "right", 2.64, -0.31))
    inputs = skills._feedback
    assert inputs.held(100.0, hand=1, bottle=True)
    with pytest.raises(ValueError, match="expired"):
        inputs.require_empty(100.0)
    await skills.handle_left_motor_state(motor(999.99, "left", 5.4, 0))
    status = skills.packing_status()
    assert status["paired_shafts"] == 0
    assert status["shaft_samples"] == (2, 1)
    assert status["shaft_age_by_hand_s"] == pytest.approx((0.01, 0.04))
    assert inputs.grasp_observed_at(1) == pytest.approx(99.96)
    with pytest.raises(ValueError, match="expired"):
        inputs.held(100.05, hand=1, bottle=True)
    with pytest.raises(ValueError, match="under load"):
        inputs.require_empty(100.0)
    await skills.handle_right_motor_state(motor(999.96, "right", 5.4, 0))
    assert "repeated" in skills.packing_status()["last_rejection"]
    await skills.handle_right_motor_state(motor(999.99, "left", 5.4, 0))
    assert "Invalid right" in skills.packing_status()["last_rejection"]
    await skills.handle_right_motor_state(motor(999.99, "right", 5.4, float("nan")))
    assert "Invalid right" in skills.packing_status()["last_rejection"]
    assert inputs.held(100.0, hand=1, bottle=True)
    assert skills.packing_status()["shaft_samples"] == (2, 1)


def test_guidance_reads_only_the_working_motor() -> None:
    inputs = PackingFeedback(SITE, bottle_only=True)
    owner = PackingActions(POLICY, "1" * 64, inputs)
    for t in (10.0, 10.12):
        inputs.count(t, _relocated(t, (0.0, 0.076), (-0.41, 0.33)))
    pose = standing()
    program = owner.prepare(PICK_BOTTLE, 10.13, pose)
    assert isinstance(program, PackingProgram) and program.hand == 1
    program.index = next(i for i, stage in enumerate(program.stages) if stage.name == "lower")
    requests: list[PickupRequest] = []
    guidance = packing_control.PickupGuidance(requests.append)
    reference = SparseReference("three_point", pose.positions[None], pose.orientations[None])
    inputs.hand(1, 10.15, motor(10.15, "right", 4.12, -0.13))
    guidance.step(program, 10.17, pose, reference, 0.3)
    assert (requests[0].shaft, requests[0].effort) == (4.12, -0.13)
    inputs.hand(0, 10.24, motor(10.24, "left", 5.4, 0))
    with pytest.raises(ValueError, match="expired"):
        guidance.step(program, 10.25, pose, reference, 0.4)
    assert len(requests) == 1


def test_recovery_requires_distinct_open_samples_from_both_drivers() -> None:
    inputs = PackingFeedback(SITE, bottle_only=True)
    inputs.hand(0, 10, motor(10, "left", 5.4, 0))
    inputs.hand(1, 10.01, motor(10.01, "right", 5.4, 0))
    inputs.hand(0, 10.05, motor(10.05, "left", 5.4, 0))
    assert not inputs.both_open(10.06, after=9.9, settling=True)
    assert not inputs.both_open(10.07, after=10.02, settling=False)
    inputs.hand(1, 10.07, motor(10.07, "right", 5.4, 0))
    assert inputs.both_open(10.07, after=9.9, settling=True)
    inputs.require_empty(10.07)
    inputs.hand(1, 10.09, motor(10.09, "right", 4.0, -0.17))
    inputs.hand(1, 10.11, motor(10.11, "right", 5.4, 0))
    assert not inputs.both_open(10.11, after=9.9, settling=True)
    with pytest.raises(ValueError, match="expired"):
        inputs.both_open(10.15, after=9.9, settling=False)


def _miss_trial(
    *,
    retry: bool,
    second_miss: bool = False,
    stop_at: str = "",
    shaft: float = 0.5,
    closing_effort: float = 0.0,
    reopen: float | None = None,
    wedge_until: str = "",
    inventory: bool = True,
) -> tuple[PackingActions, KeypointPoses, float, list[tuple[int, str]]]:
    inputs = PackingFeedback(SITE, bottle_only=True)
    for t in (10.0, 10.12):
        inputs.count(t, _view(t, 0))
    candidate = POLICY.model_copy(update={"retry_empty_close": retry})
    owner = PackingActions(candidate, "1" * 64, inputs)
    pose = standing()
    now = 10.13
    program = owner.prepare(PICK_BOTTLE, now, pose)
    assert isinstance(program, PackingProgram)
    run = ProgramExecution(
        program, "workspace", now, owner.digest, maximum_duration=program.maximum_duration
    )
    owner.execution = run
    phases: list[tuple[int, str]] = []
    while run.running and not program.waiting:
        now += 0.05
        phase = program.attempt, program.phase
        first_tick = not phases or phases[-1] != phase
        if first_tick:
            phases.append(phase)
        if program.phase == "close" and (program.attempt == 1 or second_miss):
            # An empty close can reach the commanded stop under drive effort.
            # The actor then reopens and the effort settles at the wider gap.
            position, effort = (
                (shaft, closing_effort) if first_tick or reopen == 1.0 else (4.5, 0.0)
            )
            inputs.hands(
                now,
                motor(now, "left", position, effort),
                motor(now, "right", 5.4, 0),
            )
        elif wedge_until and (
            program.phase == "open" or (program.phase == "clear" and wedge_until == "clear")
        ):
            inputs.hands(now, motor(now, "left", 5.49, -0.15), motor(now, "right", 5.4, 0))
        else:
            _hands(inputs, now, closed=not program.opening)
        if program.phase == "close" and first_tick and reopen is not None:
            program.observe_close(0.0)
            program.observe_close(reopen)
        if program.phase == stop_at:
            run.cancel("Operator stopped motion", now)
            break
        if program.needs_camera:
            assert packing_skills._view_phase(owner) == "start"
            if inventory:
                inputs.count(now, replace(_view(now, 0), loose=((-0.41, -0.27),)))
        update = run.advance(now, pose)
        if update:
            pose.positions[[4, 5, 1]] = update.target.positions
            pose.orientations[[4, 5, 1]] = update.target.orientations
    return owner, pose, now, phases


@pytest.mark.parametrize("closing_effort", [0.0, -0.3], ids=["unloaded", "under-drive"])
def test_empty_close_reobserves_displaced_bottle_before_second_grasp(closing_effort: float) -> None:
    owner, pose, now, phases = _miss_trial(retry=True, closing_effort=closing_effort)
    assert owner.execution and owner.execution.running, owner.current
    program = owner.execution.program
    assert isinstance(program, PackingProgram) and program.stock is not None
    assert program.waiting and program.phase == "lift"
    assert (1, "lift") not in phases
    start = phases.index((1, "close"))
    assert phases[start : start + 6] == [
        (1, "close"),
        (1, "open"),
        (1, "clear"),
        (1, "withdraw"),
        (1, "return"),
        (2, "raise"),
    ]
    assert program.stock.bottle is not None
    assert program.stock.bottle[:2] == pytest.approx((-0.41, -0.27))
    assert owner.context(now, None, pose).possession
    assert owner.prepare(PLACE_BOTTLE, now, pose) is program
    _follow(owner.execution, pose, _view(0, 0, placed=True))
    assert owner.current and owner.current.state == "succeeded", owner.current


@pytest.mark.parametrize("retry", (True, False))
def test_no_grasp_after_withdrawal_can_start_a_new_pick(retry: bool) -> None:
    owner, pose, now, phases = _miss_trial(retry=retry, second_miss=True)
    assert owner.current and owner.current.state == "failed"
    assert "Arms withdrawn" in owner.current.detail
    assert [i for i, phase in phases if phase == "close"] == ([1, 2] if retry else [1])
    assert not any(phase == "lift" for _, phase in phases)
    for stamp in (now + 0.1, now + 0.22):
        _hands(owner.feedback, stamp)
        owner.feedback.count(stamp, _view(stamp, 0))
    ready = owner.context(now + 0.23, None, pose)
    ready.resolve(PICK_BOTTLE, ready.revision)
    assert owner.execution is not None
    assert owner.prepare(PICK_BOTTLE, now + 0.23, pose) is not owner.execution.program


@pytest.mark.parametrize("shaft", [1.79, 2.13])
@pytest.mark.parametrize("effort", [0.0, -0.3])
def test_policy_reopening_reobserves_before_retry(shaft: float, effort: float) -> None:
    owner, _, _, phases = _miss_trial(retry=True, shaft=shaft, closing_effort=effort, reopen=0.71)
    assert owner.execution and owner.execution.running
    assert (1, "return") in phases and (2, "lift") in phases
    assert (1, "lift") not in phases


def test_ambiguous_closure_does_not_trigger_automatic_reach() -> None:
    owner, _, _, phases = _miss_trial(retry=True, shaft=2.65)
    assert owner.current and owner.current.state == "failed"
    assert "width and effort" in owner.current.detail
    assert phases[-1] == (1, "close")


def test_no_second_grasp_without_post_withdrawal_inventory() -> None:
    owner, pose, now, phases = _miss_trial(retry=True, inventory=False)
    assert phases[-1] == (1, "return")
    assert owner.current and owner.current.state == "failed"
    assert "two recent views" in owner.current.detail
    assert packing_skills._view_phase(owner) == "start"
    _hands(owner.feedback, now + 0.1)
    owner.feedback.count(now + 0.1, _view(now + 0.1, 0))
    with pytest.raises(ValueError, match="two recent views"):
        owner.prepare(PICK_BOTTLE, now + 0.1, pose)
    _hands(owner.feedback, now + 0.22)
    owner.feedback.count(now + 0.22, _view(now + 0.22, 0))
    assert isinstance(owner.prepare(PICK_BOTTLE, now + 0.22, pose), PackingProgram)


@pytest.mark.parametrize("phase", ("open", "clear", "withdraw", "return"))
def test_stop_during_missed_grasp_then_home_only_withdraws(phase: str) -> None:
    owner, pose, now, _ = _miss_trial(retry=True, stop_at=phase)
    assert owner.current and owner.current.state == "cancelled"
    assert packing_skills._view_phase(owner) is None
    home = owner.prepare_home(now, pose, pose, pose, 0.25, 1.0)
    assert isinstance(home, PackingRecovery)
    assert home.stages[0].name == ("clear" if phase == "open" else phase)
    assert home.stages[-1].name == "return"
    run = ProgramExecution(home, "workspace", now, owner.digest)
    owner.start_home(run)
    while run.running:
        now += 0.05
        _hands(owner.feedback, now)
        if home.needs_camera:
            owner.feedback.count(now, _view(now, 0))
        update = run.advance(now, pose)
        if update:
            pose.positions[[4, 5, 1]] = update.target.positions
            pose.orientations[[4, 5, 1]] = update.target.orientations
    assert run.state == "completed"
    assert owner.current and owner.current.action == RECOVER


def test_full_manifest_uses_two_loose_bottles_independent_of_detection_order() -> None:
    inputs = PackingFeedback(SITE)
    pair = ((-0.40, -0.25), (-0.40, 0.25))
    packed = ((-0.4937, 0.084), (-0.4163, 0.084), (-0.4937, 0.0), (-0.4163, 0.0))
    for i, t in enumerate((10.0, 10.12)):
        order = 1 if i else -1
        inputs.count(
            t,
            replace(
                observed(t),
                packed=packed,
                loose=pair[::order],
                loose_widths=(0.064, 0.068)[::order],
                loose_yaws=(0.0, -0.35)[::order],
            ),
        )
    stock = inputs.stock(10.13, "ready")
    assert stock.hand == 1 and stock.loose_count == 2
    assert stock.bottle_yaw == pytest.approx(-0.35)
    assert stock.bottle == pytest.approx((-0.40, 0.25, 0.75))
    assert stock.insertion == pytest.approx((-0.48, -0.08, 0.757))
    for t in (11.0, 11.12):
        inputs.count(t, replace(observed(t), packed=(*packed, (-0.4937, -0.084)), loose=pair[:1]))
    assert inputs.stock(11.13, "loaded", before=stock).packed_count == 5
    assert not inputs.source_loaded(11.13)
    next_pick = inputs.stock(11.13, "ready")
    assert next_pick.hand == 0 and next_pick.loose_count == 1
    assert next_pick.insertion == pytest.approx((-0.44, -0.076, 0.757))


def test_policy_reopening_wedged_bottle_retries_from_new_view() -> None:
    owner, _, _, phases = _miss_trial(retry=True, shaft=4.89, closing_effort=-0.31, reopen=1.0)
    assert owner.execution and owner.execution.running
    assert (1, "return") in phases and (2, "lift") in phases
    assert (1, "lift") not in phases


@pytest.mark.parametrize("until", ["open", "clear"])
def test_wedged_full_aperture_only_permits_vertical_disengagement(until: str) -> None:
    owner, _, _, phases = _miss_trial(
        retry=True, shaft=5.3, closing_effort=-0.31, reopen=1.0, wedge_until=until
    )
    assert (1, "clear") in phases and (1, "lift") not in phases
    if until == "clear":
        assert owner.current and "unloaded" in owner.current.detail
        assert (1, "withdraw") not in phases
    else:
        assert (1, "withdraw") in phases and (2, "lift") in phases
