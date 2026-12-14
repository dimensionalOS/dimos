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

"""Test the grader without an ONNX process, native gains, or a full physics episode."""

from dataclasses import replace
from typing import Any

import numpy as np
import pytest

pytest.importorskip("mujoco")
pytest.importorskip("pxr")

from dimos.evals.agents.g1_kitchen import KitchenSubject
from dimos.evals.environments.g1_kitchen import (
    HZ,
    RELEASE,
    SETTLE,
    SOLVES,
    KitchenConfig,
    KitchenEnvironment,
    KitchenSample,
    _carry_contacts,
    _delivery_checks,
    _landing_issue,
    _repick_checks,
    kitchen_metrics,
)
from dimos.evals.environments.lib.gait import GaitSample
from dimos.robot.unitree.g1.kitchen_workspace import COUNTER, TABLE
from dimos.robot.unitree.g1.manipulation import ObjectObservation
from dimos.robot.unitree.g1.tin_program import HEIGHT
from dimos.spec.actions import Action, ActionResult, Possession


def test_agent_selects_manual_locomotion_without_changing_the_drive_schedule() -> None:
    environment = KitchenEnvironment(scenario="reverse")
    first = environment.config.stick_sample(0)
    KitchenSubject(locomotion="sonic").preflight(environment)
    assert environment.locomotion == "sonic"
    assert environment.config.stick_sample(0) == first
    KitchenSubject().preflight(environment)
    assert str(environment.locomotion) == "procedural"
    assert environment.config.stick_sample(0) == first


@pytest.fixture
def repick() -> list[KitchenSample]:
    tote = "tote_sand"
    first, carry, place, align, second = (
        ActionResult(
            id=f"step_{index}",
            action=Action(verb=verb, target=tote if verb == "pick" else "counter"),
            state="succeeded",
            phase="ready",
            detail="",
        )
        for index, verb in enumerate(("pick", "carry", "place", "approach", "pick"))
    )
    table = ObjectObservation(
        time=0.0,
        object_position=(-0.47, 0.08, TABLE.height),
        object_orientation=(1.0, 0.0, 0.0, 0.0),
        finger_forces=(0.0, 0.0),
        support_force=8,
        robot_force=0,
        clearance=0,
    )
    counter = replace(table, object_position=(-0.91, 2.56, COUNTER.height))
    held = replace(
        table,
        object_position=(-0.47, 0.08, TABLE.height + 0.08),
        support_force=0,
        robot_force=40,
        finger_forces=(10, 10),
        clearance=0.08,
    )
    lift = replace(held, object_position=(-0.91, 2.56, COUNTER.height + 0.08))
    rows: list[KitchenSample] = []
    for receipt, obs in [
        (first.model_copy(update={"state": "running"}), table),
        (first, held),
        (carry, held),
        (place, counter),
        (align, counter),
        (second.model_copy(update={"state": "running"}), counter),
        *[(second, lift)] * RELEASE,
    ]:
        now = len(rows) / HZ
        pickup = first if len(rows) < 6 else second
        possession = (
            Possession(
                pickup=pickup,
                acquired_at=0.0,
                observed_at=now,
                state="held" if obs.support_force == 0 else "released",
                gripper="both",
                method="rim",
                detail="",
            )
            if rows
            else None
        )
        rows.append(
            KitchenSample(
                time=now,
                pelvis=(0.0, 0.0, 0.76),
                heading=0.0,
                torso=(0.0, 0.0, 0.8),
                feet=(),
                objects={tote: replace(obs, time=now)},
                receipt=receipt,
                possession=possession,
                foot_pitch_deg=(0.0, 0.0),
                fixture_force_n=0.0,
            )
        )
    return rows


def test_delivery_rejects_an_unload_between_clean_sensor_frames(
    repick: list[KitchenSample],
) -> None:
    delivery = [*repick[:3], *([repick[3]] * RELEASE)]
    assert "Missing solver contact" in _repick_checks(delivery, repick=False)[0]
    delivery[2] = replace(delivery[2], carry_pad_min_n=(8.0,) * 10)
    assert not _repick_checks(delivery, repick=False)
    delivery[2] = replace(delivery[2], carry_pad_min_n=(8.0,) * 4 + (0.0,) + (8.0,) * 5)
    assert "between policy frames" in _repick_checks(delivery, repick=False)[0]
    landing = delivery[-RELEASE:]
    assert _landing_issue(landing, landing[-1], "tote_sand", None) is None
    load = landing[-1].objects["tote_sand"]
    # XY alone would have treated this still-held object as delivered.
    landing[0] = replace(landing[0], objects={"tote_sand": replace(load, robot_force=2.0)})
    assert "supported and free" in str(_landing_issue(landing, landing[-1], "tote_sand", None))
    landing[0] = replace(landing[0], objects={})
    assert "Missing" in str(_landing_issue(landing, landing[-1], "tote_sand", None))


def test_initial_offer_wait_never_masks_a_contact_or_a_missing_receipt(
    repick: list[KitchenSample],
) -> None:
    carry = replace(repick[2], carry_pad_min_n=(8.0,) * SOLVES)
    delivery = [*repick[:2], carry, *([repick[3]] * RELEASE)]
    waiting = replace(repick[0], receipt=None, pickup_blocked="Load is settling")
    assert _repick_checks([waiting, *delivery], repick=False) == []
    collision = replace(waiting, fixture_force_n=2.0)
    assert "contact with a fixture" in _repick_checks([collision, *delivery], repick=False)[0]
    gap = [*delivery[:2], waiting, *delivery[2:]]
    assert "Unexpected pickup wait" in _repick_checks(gap, repick=False)[0]
    assert "Invalid wait" in _repick_checks([waiting] * (HZ + 1) + delivery, repick=False)[0]
    assert "Invalid wait" in _repick_checks([waiting, *repick])[0]
    assert _repick_checks([replace(waiting, pickup_blocked=None), *delivery], repick=False)


def test_pad_force_diagnostic_spans_two_controller_frames(repick: list[KitchenSample]) -> None:
    carry = repick[2]
    samples = [
        replace(carry, carry_pad_min_n=(8.0,) * 8 + (0.0, 0.6)),
        replace(carry, time=carry.time + 1 / HZ, carry_pad_min_n=(0.5,) + (8.0,) * 9),
    ]
    report = _carry_contacts(samples)
    assert report["solver_samples"] == 20
    assert report["below_one_n"] == 3
    assert report["longest_below_one_s"] == 0.006
    assert report["first_below_one_s"] == 0.016
    with pytest.raises(ValueError, match="pad force"):
        _carry_contacts([samples[0], carry])


@pytest.mark.parametrize("rate", [1000, 2000])
def test_finer_steps_preserve_the_clock_and_expose_a_single_weak_pad(
    repick: list[KitchenSample], rate: int
) -> None:
    config = KitchenConfig.model_validate(
        {"scenario": "reverse", "physics_hz": rate, "delay_steps": 3, "hand_delay_steps": 1}
    )
    assert KitchenConfig.model_validate_json(config.model_dump_json()) == config
    assert (config.delay_steps, config.hand_delay) == (3, 1)
    count = config.solves_per_tick
    assert count == rate // HZ
    frames = _stationary(config)
    assert kitchen_metrics(config, frames)["duration_s"] == (config.ticks + RELEASE) / HZ
    old_rate = KitchenConfig(scenario="reverse")
    assert kitchen_metrics(old_rate, frames)["issues"] == ["Incomplete observation window"]
    row = replace(repick[2], carry_pad_min_n=(8.0,) * (count - 1) + (0.5,))
    result = _carry_contacts([row], count)
    assert result["first_below_one_s"] == (count - 1) / rate
    assert result["longest_below_one_s"] == 1 / rate
    with pytest.raises(ValueError, match="pad force"):
        _carry_contacts([replace(row, carry_pad_min_n=(8.0,) * SOLVES)], count)


def test_repick_needs_two_distinct_lifts(repick: list[KitchenSample]) -> None:
    assert _repick_checks(repick) == []
    assert _repick_checks(repick[:-1]) == ["Missing sustained second lift"]
    for i in range(5, len(repick)):
        repick[i] = replace(repick[i], receipt=repick[1].receipt)
    assert "distinct" in _repick_checks(repick)[0]


@pytest.mark.parametrize(
    ("index", "changes", "reason"),
    [
        (2, {"finger_forces": (19.0, 0.0)}, "bilateral contact"),
        (3, {"support_force": 0.0}, "supported and free"),
        (4, {"robot_force": 1.0}, "supported and free"),
        (4, {"object_orientation": (0.0, 1.0, 0.0, 0.0)}, "supported and free"),
        (4, {"object_position": (-0.84, 2.56, COUNTER.height)}, "supported and free"),
        (5, {"object_position": (-0.47, 0.08, TABLE.height)}, "supported and free"),
        (-1, {"clearance": 0.04}, "bilateral lift"),
        (-1, {"time": 0.0}, "fresh tote evidence"),
    ],
)
def test_successful_receipts_cannot_hide_a_lost_grip_or_a_disturbed_release(
    repick: list[KitchenSample], index: int, changes: dict[str, Any], reason: str
) -> None:
    sample = repick[index]
    bad = replace(sample.objects["tote_sand"], **changes)
    repick[index] = replace(sample, objects={"tote_sand": bad})
    assert reason in _repick_checks(repick)[0]


def test_repick_rejects_a_single_collision(repick: list[KitchenSample]) -> None:
    repick[2] = replace(repick[2], fixture_force_n=None)
    assert "Missing fixture" in _repick_checks(repick)[0]
    repick[2] = replace(repick[2], fixture_force_n=8.5)
    assert "contact with a fixture" in _repick_checks(repick)[0]


@pytest.fixture
def deliveries() -> list[KitchenSample]:
    frames: list[KitchenSample] = []
    objects = {
        f"tin_{k + 1}": ObjectObservation(
            time=0.0,
            object_position=(x, 0.17, TABLE.height + HEIGHT / 2),
            object_orientation=(1.0, 0.0, 0.0, 0.0),
            finger_forces=(0.0, 0.0),
            support_force=1.86,
            robot_force=0,
            clearance=0,
        )
        for k, x in enumerate((-1.39, -1.21))
    }

    def append(receipt: ActionResult, hand: Possession | None = None) -> None:
        t = len(frames) / HZ
        frames.append(
            KitchenSample(
                time=t,
                pelvis=(0.0, 0.0, 0.76),
                heading=0.0,
                torso=(0.0, 0.0, 0.8),
                feet=(),
                objects={name: replace(obs, time=t) for name, obs in objects.items()},
                receipt=receipt,
                possession=hand,
                foot_pitch_deg=(0.0, 0.0),
            )
        )

    for i, tin in enumerate(objects):
        x = objects[tin].object_position[0]
        approach, pick, navigate, place = (
            ActionResult(
                id=f"{verb}_{tin}",
                action=Action(
                    verb=verb, target=tin if verb in ("approach", "pick") else f"{tin}/counter"
                ),
                state="succeeded",
                phase="ready",
                detail="",
            )
            for verb in ("approach", "pick", "navigate", "place")
        )
        append(approach)
        held = Possession(
            pickup=pick,
            acquired_at=len(frames) / HZ,
            observed_at=len(frames) / HZ,
            state="held",
            gripper=("right", "left")[i],
            method="pinch",
            detail="",
        )
        objects[tin] = replace(
            objects[tin], support_force=0.0, finger_forces=(0.0, 12.0) if i == 0 else (12.0, 0.0)
        )
        append(pick, held)
        for t, y in enumerate(np.linspace(0.17, 2.44, HZ)):
            objects[tin] = replace(objects[tin], object_position=(x, float(y), 1.1))
            status = "succeeded" if t == HZ - 1 else "running"
            append(navigate.model_copy(update={"state": status}), held)
        objects[tin] = replace(
            objects[tin],
            object_position=(x, 2.44, COUNTER.height + HEIGHT / 2),
            finger_forces=(0.0, 0.0),
            support_force=1.86,
        )
        for _ in range(RELEASE + 1):
            append(
                place, held.model_copy(update={"state": "released", "observed_action_id": place.id})
            )
    return frames


def test_delivery_requires_a_continuous_receipt_chain(deliveries: list[KitchenSample]) -> None:
    assert _delivery_checks(deliveries) == []
    assert _delivery_checks(deliveries[:-1]) == ["Missing observation after withdrawal"]
    deliveries[2] = replace(deliveries[2], receipt=None)
    assert _delivery_checks(deliveries) == ["Missing receipt during the routine"]


@pytest.mark.parametrize("state", ["failed", "cancelled"])
def test_delivery_reports_why_it_stopped_before_counting_steps(
    deliveries: list[KitchenSample], state: str
) -> None:
    step = next(
        i for i, row in enumerate(deliveries) if row.receipt and row.receipt.id == "pick_tin_2"
    )
    row = deliveries[step]
    assert row.receipt
    stopped = row.receipt.model_copy(
        update={"state": state, "phase": "lower", "detail": "Open hand touching the rim"}
    )
    deliveries[step:] = [replace(row, receipt=stopped)]
    assert _delivery_checks(deliveries) == [
        f"pick tin_2 {state} during lower. Open hand touching the rim"
    ]


@pytest.mark.parametrize("problem", ["other_hand", "lost_grip", "stale", "supported"])
def test_one_missing_carry_observation_invalidates_success(
    deliveries: list[KitchenSample], problem: str
) -> None:
    row = deliveries[HZ]
    objects = row.objects.copy()
    item = objects["tin_1"]
    objects["tin_1"] = {
        "other_hand": replace(item, finger_forces=(12.0, 0.0)),
        "lost_grip": replace(item, finger_forces=(0.0, 2.9)),
        "stale": replace(item, time=row.time - 0.5),
        "supported": replace(item, support_force=1.9),
    }[problem]
    deliveries[HZ] = replace(row, objects=objects)
    assert _delivery_checks(deliveries) == ["Unverified grip on tin_1 at 1.00 s"]


def test_first_item_must_still_be_on_the_counter_after_second_release(
    deliveries: list[KitchenSample],
) -> None:
    frames = deliveries[-1].objects
    frames["tin_1"] = replace(frames["tin_1"], support_force=0.0)
    assert _delivery_checks(deliveries) == ["tin_1 did not stay upright and free on the counter"]


def test_held_object_cannot_be_substituted_for_release(deliveries: list[KitchenSample]) -> None:
    row = deliveries[-1]
    hand = row.possession
    assert hand is not None
    deliveries[-1] = replace(
        row, possession=hand.model_copy(update={"observed_action_id": hand.pickup.id})
    )
    assert _delivery_checks(deliveries) == ["Unverified release or withdrawal of tin_2"]


def _stationary(config: KitchenConfig) -> list[KitchenSample]:
    still = GaitSample(0, False, (155.0, 155.0), (0.0, 0.0), (0.0, 0.0), (0.0, 0.0))
    return [
        KitchenSample(
            t / HZ,
            (0.0, 0.0, 0.77),
            0.0,
            (0.0, 0.0, 0.81),
            tuple(
                replace(still, time=(t * config.solves_per_tick + k) / config.physics_hz)
                for k in range(config.solves_per_tick)
            ),
            {},
            None,
            None,
            (0.0, 0.0),
        )
        for t in range(SETTLE + config.ticks + RELEASE)
    ]


@pytest.mark.parametrize(
    ("phase", "pitch", "expected"),
    [
        ("walk", (9.0, 12.0), 0.0),
        ("settle", (0.0, 12.0), 0.0),
        ("settle", (9.0, 12.0), 9.0),
        ("at_counter", (9.0, 6.0), 6.0),
        ("place", (12.0, 5.0), 5.0),
    ],
)
def test_a_successful_receipt_cannot_hide_a_tip_onto_both_toes(
    deliveries: list[KitchenSample], phase: str, pitch: tuple[float, float], expected: float
) -> None:
    config = KitchenConfig(scenario="clear_table")
    idle = _stationary(KitchenConfig(scenario="reverse"))
    frames = idle[:SETTLE] + [
        replace(row, feet=idle[i + SETTLE].feet) for i, row in enumerate(deliveries)
    ]
    index = SETTLE + HZ + (2 if phase == "place" else 0)
    row = frames[index]
    assert row.receipt
    frames[index] = replace(
        row, receipt=row.receipt.model_copy(update={"phase": phase}), foot_pitch_deg=pitch
    )
    metrics = kitchen_metrics(config, frames)
    assert metrics["counter_tip_deg"] == expected
    assert metrics["issues"] == (
        ["Both heels tipped up while setting down a load"] if expected > 4 else []
    )


def test_stationary_body_does_not_win_on_jerk_and_slip() -> None:
    config = KitchenConfig(scenario="reverse")
    frames = _stationary(config)
    grade = kitchen_metrics(config, frames)
    assert grade["slip_m"] == 0 and grade["clear_steps"] == 0
    assert grade["issues"] == [
        "Reverse travel or final heading out of bounds",
        "Incomplete or low-clearance steps",
    ]
    del frames[-2]
    assert kitchen_metrics(config, frames)["issues"] == ["Non-contiguous controller recording"]


@pytest.mark.parametrize("scenario", ["reverse", "weave", "pivot"])
def test_handheld_schedule_holds_between_samples_and_sends_one_release(scenario: str) -> None:
    config = KitchenConfig.model_validate({"scenario": scenario})
    schedule = [config.stick_sample(t) for t in range(config.ticks + RELEASE)]
    edges = [tick for tick, sample in enumerate(schedule[: config.ticks]) if sample is not None]
    assert edges[0] == 0
    assert set(np.diff(edges)) == {3, 4}
    assert abs(len(edges) * 0.066 - config.ticks / HZ) < 0.066
    assert schedule[config.ticks :] == [(0, 0, 0)] + [None] * (RELEASE - 1)
    if scenario == "weave":
        commands = np.array([schedule[tick] for tick in edges])
        np.testing.assert_allclose(commands[:, 0], -0.18)
        assert np.min(commands[:, 1]) < -0.06 and np.max(commands[:, 1]) > 0.06
        assert np.min(commands[:, 2]) < -0.20 and np.max(commands[:, 2]) > 0.20
        assert np.max(np.abs(np.diff(commands[:, 2]))) < 0.04


def test_autonomous_walk_does_not_inject_a_stick() -> None:
    with pytest.raises(ValueError, match="crossing"):
        KitchenConfig(scenario="clear_table").stick_sample(0)


def test_return_to_table_releases_then_reverses_and_requires_both_legs() -> None:
    config = KitchenConfig(scenario="return")
    schedule = [config.stick_sample(t) for t in range(config.ticks + RELEASE)]
    assert schedule[0] == (-0.2, 0.0, 0.0)
    assert schedule[4 * HZ] == (0.0, 0.0, 0.0)
    assert not any(schedule[4 * HZ + 1 : 4 * HZ + 10])
    assert schedule[4 * HZ + 10] == (0.2, 0.0, 0.0)
    assert schedule[config.ticks :] == [(0, 0, 0)] + [None] * (RELEASE - 1)

    frames = _stationary(config)
    grade = kitchen_metrics(config, frames)
    assert "Missing return trip or heading" in grade["issues"]
    for i, sample in enumerate(frames[SETTLE:]):
        x = -0.2 * min(i / HZ, 4.0) + 0.2 * np.clip(i / HZ - 4.2, 0.0, 3.8)
        frames[i + SETTLE] = replace(sample, pelvis=(x, 0.0, 0.77))
    grade = kitchen_metrics(config, frames)
    assert grade["away_m"] == pytest.approx(0.8)
    assert grade["return_m"] == pytest.approx(0.76)
    assert grade["issues"] == ["Incomplete or low-clearance steps"]


def test_sidestep_checks_both_directions_and_the_stop_between_them() -> None:
    config = KitchenConfig(scenario="sidestep", delay_steps=9)
    schedule = [config.stick_sample(t) for t in range(config.ticks + RELEASE)]
    assert schedule[0] == (0.0, 0.2, 0.0)
    assert schedule[4 * HZ : 5 * HZ] == [(0, 0, 0)] + [None] * (HZ - 1)
    assert schedule[5 * HZ] == (0.0, -0.2, 0.0)
    assert schedule[9 * HZ :] == [(0, 0, 0)] + [None] * (RELEASE - 1)

    frames = _stationary(config)
    assert "Missing lateral travel or heading" in kitchen_metrics(config, frames)["issues"]
    # Facing south, a left step advances along the world's positive X axis.
    for i, sample in enumerate(frames[SETTLE:]):
        x = 0.15 * min(i / HZ, 4.0, max(0.0, 9.0 - i / HZ))
        frames[i + SETTLE] = replace(sample, pelvis=(x, 0.0, 0.77), heading=-np.pi / 2)
    grade = kitchen_metrics(config, frames)
    assert grade["left_m"] == pytest.approx(0.60)
    assert grade["right_m"] == pytest.approx(0.60)
    assert grade["issues"] == ["Incomplete or low-clearance steps"]

    middle = SETTLE + 4 * HZ + HZ // 2
    frames[middle] = replace(frames[middle], pelvis=(0.74, 0.0, 0.77))
    assert "Excessive travel between sidesteps" in kitchen_metrics(config, frames)["issues"]
    frames[middle] = replace(frames[middle], pelvis=(0.60, 0.0, 0.77), heading=-np.pi / 2 + 0.25)
    assert "Excessive travel between sidesteps" in kitchen_metrics(config, frames)["issues"]
    frames[-1] = replace(frames[-1], pelvis=(0.60, 0.0, 0.77))
    assert "Missing lateral travel or heading" in kitchen_metrics(config, frames)["issues"]


def test_loaded_turn_reports_a_low_right_step_and_the_exact_impact(
    deliveries: list[KitchenSample],
) -> None:
    config = KitchenConfig(scenario="clear_table")
    idle = _stationary(KitchenConfig(scenario="reverse"))
    frames = idle[:SETTLE] + [
        replace(row, feet=idle[i + SETTLE].feet) for i, row in enumerate(deliveries)
    ]
    first = SETTLE + 2
    for tick in range(HZ):
        row = frames[first + tick]
        assert row.receipt
        feet = list(row.feet)
        # One 120 ms swing, only 7 mm clear. Just before touchdown both
        # soles are lightly loaded for one physics step.
        for substep, sample in enumerate(feet):
            i = tick * SOLVES + substep
            if 40 <= i < 100:
                feet[substep] = replace(
                    sample,
                    normal_force=(0.0 if i == 99 else 310.0, 0.0),
                    clearance=(0.0, 0.007),
                )
            elif i == 100:
                feet[substep] = replace(sample, normal_force=(0.0, 932.0))
        frames[first + tick] = replace(
            row, receipt=row.receipt.model_copy(update={"phase": "turn"}), feet=tuple(feet)
        )

    grade = kitchen_metrics(config, frames)
    assert grade["issues"] == ["Unstable support or hard impact"]
    (turn,) = grade["crossings"][0]["phases"]
    assert turn["phase"] == "turn"
    assert turn["start_s"] == pytest.approx(2 / HZ)
    assert turn["steps_by_foot"] == (0, 0)
    assert turn["landings_by_foot"] == (0, 1)
    assert turn["unsupported_s"] == pytest.approx(0.002)
    assert turn["first_unsupported_at_s"] == pytest.approx(0.198)
    assert turn["peak_foot_force_n"] == 932.0
    assert turn["peak_foot_force_at_s"] == pytest.approx(0.2)
    assert grade["first_unsupported_at_s"] == pytest.approx(2 / HZ + 0.198)
    assert grade["crossings"][1]["first_unsupported_at_s"] is None
