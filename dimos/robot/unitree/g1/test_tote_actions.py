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

"""Physical evidence, admission and task-frame tests for the apartment interaction."""

from dataclasses import replace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.control.holosoma.models import MODEL_DIR
from dimos.control.holosoma.reference import GlobalReference
from dimos.manipulation.grasping.rim import RimApproach
from dimos.robot.unitree.g1.kitchen_actions import KitchenActions
from dimos.robot.unitree.g1.kitchen_workspace import SAGE, SAND, Measurement, Station, TaskFrame
from dimos.robot.unitree.g1.manipulation import ProgramExecution
from dimos.robot.unitree.g1.motion_reference import KeypointPoses
from dimos.robot.unitree.g1.motion_trajectory import FivePointTrajectory
from dimos.robot.unitree.g1.test_tin_actions import QUAT, tin_sample
from dimos.robot.unitree.g1.tin_program import EDGE, LEFT, RIGHT
from dimos.robot.unitree.g1.tote_actions import ToteActions
from dimos.robot.unitree.g1.tote_execution import TASK_OBJECT
from dimos.robot.unitree.g1.tote_program import ToteProgram, pickup_stages
from dimos.robot.unitree.g1.tote_walk import PickupSteps
from dimos.sim2.contacts import ContactForce, ContactSnapshot
from dimos.simulation.scenes.kitchen_living.observations import (
    KitchenFrame,
    KitchenObject,
    NearbyBody,
)
from dimos.simulation.scenes.kitchen_living.table import TableFixture
from dimos.spec.actions import Action

BODY = "/apartment/tote_sand"


def scene(
    stamp: float = 100.0,
    *,
    support: float = 8.0,
    grip: float = 0.0,
    height: float = 0.72,
    drop_pad: bool = False,
) -> KitchenObject:
    def force(a: str, b: str, amount: float) -> ContactForce:
        return ContactForce(
            body_a=a, body_b=b, normal_on_b=(0, 0, 1), normal_force_n=amount, point=(0, 0, height)
        )

    return KitchenObject(
        frame_id="apartment",
        main_pose=(0.12, 0.08, 0, 0, 0, 1, 0),
        body_path=BODY,
        neighbors=(),
        size=(0.30, 0.20, 0.15),
        snapshot=ContactSnapshot(
            ts=stamp,
            entity="tote_sand",
            backend="mujoco",
            pose=(-0.47, 0.08, height, 0, 0, 0, 1),
            velocity=(0.0,) * 6,
            contacts=(
                force("world", BODY, support),
                force("main/left_hand/finger_1", BODY, grip),
                force("main/left_hand/finger_2", BODY, grip * 2),
                force(BODY, "main/right_hand/finger_1", grip),
                force(BODY, "main/right_hand/finger_2", 0 if drop_pad else grip),
            ),
        ),
    )


def test_frame_round_trip_includes_all_hands_feet_and_orientations() -> None:
    frame = TaskFrame.from_object(scene())
    rng = np.random.default_rng(42)
    points = KeypointPoses(
        rng.normal(size=(6, 3)), Rotation.random(6, random_state=rng).as_quat(scalar_first=True)
    )
    world = frame.task(points)
    np.testing.assert_allclose(
        world.positions[0], np.array([0.12, 0.08, 0]) + points.positions[0] * [-1, -1, 1]
    )
    path = frame.local_walk(
        FivePointTrajectory(np.stack([world.positions] * 5), np.stack([world.orientations] * 5))
    )
    np.testing.assert_allclose(path.positions, np.stack([points.positions] * 5))
    np.testing.assert_allclose(path.orientations, np.stack([points.orientations] * 5))


def test_opposing_pads_and_world_support_are_independent() -> None:
    measured = Measurement.read(scene(grip=9, drop_pad=True), 4.0)
    assert measured.observation.finger_forces == (9, 0)
    assert measured.robot_force == 36
    assert measured.observation.support_force == 8
    assert measured.observation.clearance == pytest.approx(0)
    assert not measured.released_at(TASK_OBJECT, np.array([1.0, 0, 0, 0]))
    assert Measurement.read(scene(), 4.0).released_at(TASK_OBJECT, np.array([1.0, 0, 0, 0]))


def test_revalidate_selection_and_never_treat_an_old_frame_as_live() -> None:
    actions = ToteActions()
    root, quat = np.array([0.0, 0.0, 0.77]), np.array([1.0, 0, 0, 0])
    pick = Action(verb="pick", target="tote_sand")
    actions.observe(scene(), 1, 100.02)
    ctx = actions.context(1, root, quat, None)
    assert ctx.age_s == pytest.approx(0.02)
    assert ctx.resolve(pick, ctx.revision).reason is None
    with pytest.raises(ValueError, match="expired"):
        ctx.resolve(pick, "stale")
    with pytest.raises(ValueError, match="Requires"):
        ctx.resolve(Action(verb="carry", target="counter"), ctx.revision)
    with pytest.raises(ValueError, match="unavailable"):
        ctx.resolve(Action(verb="pick", target="tote_sage"), ctx.revision)
    actions.observe(scene(), 50, 100)
    with pytest.raises(ValueError, match="expired"):
        actions.context(1.09, root, quat, None).resolve(pick, ctx.revision)
    distant = actions.context(1, root + np.array([0.25, 0, 0]), quat, None)
    assert distant.offers[0].verb == "approach" and distant.offers[0].reason
    with pytest.raises(ValueError, match="Drive to the table aisle. Keep this heading"):
        distant.resolve(pick, ctx.revision)
    actions.observe(scene(101).model_copy(update={"size": (0.4, 0.3, 0.2)}), 2, 101)
    with pytest.raises(ValueError, match="30 x 20"):
        actions.fresh(2)


def test_hand_choice_waits_for_evidence_and_does_not_open_on_loss() -> None:
    actions = ToteActions()
    actions.observe(scene(), 1, 100)
    start = KeypointPoses(np.zeros((6, 3)), np.tile([1.0, 0, 0, 0], (6, 1)))
    program = actions.prepare(start, 1)
    run = ProgramExecution(program, "odom", 1, actions.digest)
    actions.start(Action(verb="pick", target="tote_sand"), run)
    program.index = 5
    program.reference_end = 1.0
    wrists = KeypointPoses(
        program.stages[5].target.positions[:2], program.stages[5].target.orientations[:2]
    )
    for t in (1.3, 1.52, 2.0, 2.3):
        evidence = Measurement.read(scene(grip=12, support=0, height=0.86), t)
        assert program.step(t, wrists, settled=True, observation=evidence.observation) is None
    actions.refresh()
    assert actions.state == "lifted" and program.waiting and not program.opening
    lost = scene(support=0, height=0.86)
    program.step(2.4, wrists, settled=True, observation=Measurement.read(lost, 2.4).observation)
    with pytest.raises(ValueError, match="Lost bilateral"):
        program.step(3.0, wrists, settled=True, observation=Measurement.read(lost, 3.0).observation)
    assert not program.opening


def _settling() -> tuple[ToteActions, ProgramExecution, ToteProgram]:
    actions = ToteActions()
    actions.observe(scene(), 1, 100)
    start = KeypointPoses(np.zeros((6, 3)), np.tile([1.0, 0, 0, 0], (6, 1)))
    program = actions.prepare(start, 1)
    run = ProgramExecution(program, "odom", 1, actions.digest)
    actions.start(Action(verb="pick", target="tote_sand"), run)
    program.index = 5
    program.waiting = True
    actions.refresh()
    actions.start(Action(verb="place", target="source"), run)
    program.index = len(program.stages) - 1
    assert program.phase == "settle"
    return actions, run, program


@pytest.mark.parametrize("recovers", [True, False])
def test_settle_restarts_dwell_after_one_uncertain_capture(recovers: bool) -> None:
    actions, _, program = _settling()
    program.reference_end = 1.65
    target = program.stages[-1].target
    wrists = KeypointPoses(target.positions[:2], target.orientations[:2])

    def update(i: int) -> None:
        now = 1 + i * 0.02
        stamp = now + 99
        reading = scene(stamp, support=0 if i == 42 or (i > 65 and not recovers) else 8)
        actions.observe(reading, now, stamp)
        program.step(
            now, wrists, settled=True, observation=Measurement.read(reading, now).observation
        )

    for i in range(1, 66):
        update(i)
    assert not program.done
    assert "Confirming hands-free support" in (program.wait_reason or "")
    if recovers:
        for i in range(66, 94):
            update(i)
        assert program.done
    else:
        with pytest.raises(ValueError, match="Physical progress gate timed out"):
            for i in range(66, 240):
                update(i)


def test_invalid_capture_cancels_the_programs_release_confirmation() -> None:
    actions, _, program = _settling()
    for i in range(1, 62):
        stamp = 100 + i * 0.02
        actions.observe(scene(stamp), stamp - 99, stamp)
    assert program.release_dwell_s is not None and program.release_dwell_s >= 1.0
    actions.invalidate("camera disconnected")
    assert program.release_dwell_s == 0.0


@pytest.mark.parametrize("gap", [False, True])
def test_release_verdict_is_latched_before_the_next_observation(gap: bool) -> None:
    actions, run, _ = _settling()
    for i in range(1, 62):
        if gap and i in (38, 39, 40):
            continue
        stamp = 100 + i * 0.02
        actions.observe(scene(stamp), stamp - 99, stamp)
    run.state = "completed"
    actions.refresh()
    # Additional sensor frames after completion have no bearing on the
    # already measured placement, regardless of UI or agent polling rate.
    for i in range(1, 60):
        stamp = 102 + i * 0.02
        actions.observe(scene(stamp), stamp - 99, stamp)
    ctx = actions.context(4.18, np.array([0.0, 0.0, 0.77]), np.array([1.0, 0, 0, 0]), None)
    assert ctx.current is not None
    assert ctx.current.state == ("failed" if gap else "succeeded")
    if not gap:
        assert ctx.state == "set_down"
        pick = next(o for o in ctx.offers if o.verb == "pick")
        align = next(o for o in ctx.offers if o.verb == "approach")
        assert ctx.state not in pick.requires and ctx.state in align.requires
        assert align.produces in pick.requires
        assert all(
            o.produces == ctx.state
            for o in ctx.offers
            if o.verb == "place" and o.target != "counter"
        )


def standing(x: float = 0.0) -> KeypointPoses:
    positions = np.array(
        [
            [0, 0, 0.77],
            [0, 0, 0.81],
            [-0.01, -0.13, 0.035],
            [-0.01, 0.13, 0.035],
            [0.12, 0.21, 0.75],
            [0.12, -0.21, 0.75],
        ]
    )
    positions[:, 0] += x
    return KeypointPoses(positions, np.tile([1.0, 0, 0, 0], (6, 1)))


@pytest.mark.parametrize("measured_x,expected", [(0.01, "succeeded"), (-0.32, "failed")])
def test_walk_to_mark_rechecks_measured_pose_and_empty_hands(
    measured_x: float, expected: str
) -> None:
    actions = ToteActions()
    actions.observe(scene(), 1, 100)
    start = standing(-0.32)
    ctx = actions.context(1, start.positions[0], start.orientations[0], None)
    action = Action(verb="approach", target="table")
    assert ctx.resolve(action, ctx.revision).reason is None
    with pytest.raises(ValueError, match="approach"):
        ctx.resolve(Action(verb="pick", target="tote_sand"), ctx.revision)
    neutral = standing()
    neutral.positions[:, 2] -= 0.77
    program = actions.prepare_move(action, start, neutral, 1, 0.25, 1)
    assert program.stages[-1].duration >= 0.32 * 1.875 / 0.25
    run = ProgramExecution(program, "odom", 1, actions.digest)
    actions.start(action, run)
    run.state = "completed"
    actions.refresh(standing(measured_x))
    assert actions.current is not None and actions.current.state == expected
    # Successful or failed, the old click cannot be repeated.
    with pytest.raises(ValueError, match="expired"):
        actions.context(1, start.positions[0], start.orientations[0], None).resolve(
            action, ctx.revision
        )


def test_recovery_releases_only_under_support_and_waits_for_clearance() -> None:
    actions = ToteActions()
    actions.state = "interrupted"
    action = Action(verb="recover", target="table")
    start = standing()
    neutral = standing()
    neutral.positions[:, 2] -= 0.77
    actions.observe(scene(grip=9, support=3), 1, 100)
    ctx = actions.context(1, start.positions[0], start.orientations[0], None)
    with pytest.raises(ValueError, match="release"):
        ctx.resolve(action, ctx.revision)
    actions.observe(scene(101, grip=9), 2, 101)
    ctx = actions.context(2, start.positions[0], start.orientations[0], None)
    assert ctx.resolve(action, ctx.revision).label == "Release and reset"
    program = actions.prepare_move(action, start, neutral, 2, 0.25, 1)
    assert program.stages[0].name == "open_grip"
    wrists = KeypointPoses(start.positions[4:6], start.orientations[4:6])
    program.step(
        2, wrists, settled=True, observation=Measurement.read(scene(grip=9), 2).observation
    )
    assert (
        program.step(
            4, wrists, settled=True, observation=Measurement.read(scene(grip=9), 4).observation
        )
        is None
    )
    assert program.phase == "open_grip" and program.wait_reason
    assert (
        program.step(
            4.02, wrists, settled=True, observation=Measurement.read(scene(), 4.02).observation
        )
        is not None
    )


def test_second_table_mark_shares_reach_with_torso_and_measures_target() -> None:
    actions = ToteActions()
    actions.candidate = actions.candidate.model_copy(update={"pickup_steps": PickupSteps()})
    actions.observe(scene(), 1, 100)
    program = actions.prepare(standing(), 1)
    run = ProgramExecution(program, "odom", 1, actions.digest)
    actions.start(Action(verb="pick", target="tote_sand"), run)
    program.index = 5
    program.waiting = True
    actions.refresh()
    actions.start(Action(verb="place", target="table_left"), run)
    place = next(s for s in program.stages if s.name == "place")
    lift = program.stages[5]
    assert place.object_goal is not None
    assert place.object_goal.positions[0, 1] == pytest.approx(-0.065)
    np.testing.assert_allclose(
        place.target.positions[2] - lift.target.positions[2],
        0.5 * (actions.destination - TASK_OBJECT),
        atol=0.001,
    )
    np.testing.assert_allclose(place.target.positions[:2, 1] - lift.target.positions[:2, 1], -0.145)


def test_measured_table_limits_destinations_and_uses_actual_height() -> None:
    fixture = TableFixture(
        video_sha256="0" * 64,
        survey_sha256="a" * 64,
        table_m=(2, 0.94, 0.736),
        rim_envelope_m=(0.296, 0.204, 0.149),
        pickup_m=(0.71, 0.13),
        yaw_rad=0,
        clear_interval_m=(-0.08, 0.04),
        review="Clear outer strip only",
        scale_sensitivity=0.01,
        landmark_sensitivity_m=0.002,
        fit_error_m=0.002,
    )
    actions = ToteActions()
    root, quat = np.array([0.0, 0.0, 0.77]), np.array([1.0, 0.0, 0.0, 0.0])
    actions.observe(scene(height=0.736).model_copy(update={"table_fixture": fixture}), 1, 100)
    ctx = actions.context(1, root, quat, None)
    assert ctx.resolve(Action(verb="pick", target="tote_sand"), ctx.revision)
    extended = fixture.model_copy(update={"clear_depth_m": (-0.05, 0.01)})
    second = ToteActions()
    second.observe(scene(height=0.736).model_copy(update={"table_fixture": extended}), 1, 100)
    patch = {o.target: o for o in second.context(1, root, quat, None).offers if o.region}
    assert patch["table_l80_away50"].position == pytest.approx((-0.52, 0, 0.736))
    assert "table_l80_near50" not in patch
    assert "table_l90_away50" not in patch
    assert actions.fresh(1).observation.clearance == pytest.approx(0)
    assert not any(o.target in {"counter", "table_left"} for o in ctx.offers)
    goal = next(o for o in ctx.offers if o.target == "table_center")
    assert goal.position == pytest.approx((-0.47, 0.08, 0.736))
    assert {o.target for o in ctx.offers if o.region} == {
        "table_center",
        *(f"table_l{i}" for i in range(10, 81, 10)),
    }
    with pytest.raises(ValueError, match="unavailable"):
        ctx.resolve(Action(verb="carry", target="counter"), ctx.revision)
    actions.observe(scene(stamp=100.02), 1.02, 100.02)
    with pytest.raises(ValueError, match="workspace changed"):
        actions.fresh(1.02)


def test_placement_samples_are_stable_across_observations_and_resolve_to_the_exact_goal() -> None:
    actions = ToteActions()
    actions.observe(scene(), 1, 100)
    program = actions.prepare(standing(), 1)
    run = ProgramExecution(program, "odom", 1, actions.digest)
    actions.start(Action(verb="pick", target="tote_sand"), run)
    program.index = 5
    program.waiting = True
    actions.refresh()
    actions.observe(scene(100.02, height=0.80, support=0, grip=15), 1.02, 100.02)
    root, quat = np.array([0.0, 0.0, 0.77]), np.array([1.0, 0, 0, 0])
    ctx = actions.context(1.02, root, quat, None)
    marks = [o for o in ctx.offers if o.region == "pickup_table"]
    assert len(marks) == 45
    assert (marks[0].target, marks[14].target) == ("table_left", "table_center")
    assert len({o.target for o in marks}) == len(marks)
    for name, x in (("table_l90_away50", -0.52), ("table_l90_near50", -0.42)):
        choice = ctx.resolve(Action(verb="place", target=name), ctx.revision)
        assert choice.position == pytest.approx((x, -0.01, 0.72))
    assert marks[0].footprint and len(marks[0].footprint) == 4
    np.testing.assert_allclose(np.ptp(marks[0].footprint, axis=0), [0.30, 0.20])
    requested = Action(verb="place", target="table_l90")
    assert ctx.resolve(requested, ctx.revision).position == pytest.approx((-0.47, -0.01, 0.72))
    with pytest.raises(ValueError, match="Too close"):
        ctx.resolve(Action(verb="place", target="table_l20"), ctx.revision)
    with pytest.raises(ValueError, match="unavailable"):
        ctx.resolve(Action(verb="place", target="table_l190"), ctx.revision)
    with pytest.raises(ValueError, match="Unknown"):
        actions.start(Action(verb="place", target="table_l190"), run)
    assert program.waiting
    actions.start(requested, run)
    place = next(s for s in program.stages if s.name == "place")
    assert place.object_goal is not None
    np.testing.assert_allclose(place.object_goal.positions[0], [-0.47, -0.01, 0.72])


def test_fixed_exclusion_applies_to_the_specific_sweep_while_holding() -> None:
    layout = TableFixture.model_validate(
        {
            "video_sha256": "0" * 64,
            "survey_sha256": "a" * 64,
            "table_m": [2, 0.94, 0.72],
            "rim_envelope_m": [0.30, 0.20, 0.15],
            "pickup_m": [0.71, 0.13],
            "yaw_rad": 0,
            "clear_interval_m": [-0.15, 0.04],
            "clear_depth_m": [-0.05, 0.05],
            "review": "Mug and handle marked in three views",
            "scale_sensitivity": 0.01,
            "landmark_sensitivity_m": 0.002,
            "fit_error_m": 0.003,
            "obstacles": [
                {"landmark": "mug", "offset_m": [-0.317, -0.363], "size_m": [0.19, 0.12, 0.12]}
            ],
        }
    )
    actions = ToteActions()
    actions.observe(scene().model_copy(update={"table_fixture": layout}), 1, 100)
    actions.prepare(standing(), 1)
    actions.state = "lifted"
    raised = scene(100.02, height=0.8, support=0, grip=15).model_copy(
        update={"table_fixture": layout}
    )
    actions.observe(raised, 1.02, 100.02)
    ctx = actions.context(1.02, np.array([0.0, 0.0, 0.77]), np.array([1.0, 0, 0, 0]), None)
    for target in ("table_left", "table_left_near50", "table_l130_away50"):
        ctx.resolve(Action(verb="place", target=target), ctx.revision)
    with pytest.raises(ValueError, match="blocked by mug"):
        ctx.resolve(Action(verb="place", target="table_left_away50"), ctx.revision)


def test_a_moved_object_can_block_an_existing_choice_even_with_the_same_revision() -> None:
    actions = ToteActions()
    root, quat = np.array([0.0, 0.0, 0.77]), np.array([1.0, 0, 0, 0])
    actions.observe(scene(), 1, 100)
    actions.prepare(standing(), 1)
    actions.state = "lifted"
    target = Action(verb="place", target="table_left")
    actions.observe(scene(100.02, height=0.8, support=0, grip=15), 1.02, 100.02)
    revision = actions.revision
    actions.context(1.02, root, quat, None).resolve(target, revision)
    body = NearbyBody(name="mug", position=(-0.47, -0.232, 0.78), radius_m=0.045)
    for i, (other, reason) in enumerate((((body,), "blocked by mug"), (None, "Waiting for all"))):
        t = 0.04 + i * 0.02
        view = scene(100 + t, height=0.80, support=0, grip=15).model_copy(
            update={"neighbors": other}
        )
        actions.observe(view, 1 + t, 100 + t)
        ctx = actions.context(1 + t, root, quat, None)
        assert revision == ctx.revision
        with pytest.raises(ValueError, match=reason):
            ctx.resolve(target, revision)
        if other:
            ctx.resolve(Action(verb="place", target="table_l80"), revision)


def at_counter(
    stamp: float, *, x: float = -0.849, support: float = 8.3, grip: float = 0.0
) -> KitchenObject:
    obj = scene(stamp, support=support, grip=grip, height=0.913)
    pose = (x, 2.547, 0.913, *Rotation.from_euler("z", -np.pi / 2).as_quat())
    return obj.model_copy(update={"snapshot": obj.snapshot.model_copy(update={"pose": pose})})


@pytest.mark.parametrize("x", [-0.86, -1.26])
def test_step_back_checks_the_selected_counter_spot_and_withdraws_straight(x: float) -> None:
    actions = ToteActions()
    actions.state = "placed"
    actions.destination = np.array([x, 2.58, 0.9125])
    actions.destination_quat = Rotation.from_euler("z", -np.pi / 2).as_quat(scalar_first=True)
    root = np.array([0.12 - x, 0.08 - 2.13, 0.785])
    quat = Rotation.from_euler("z", -np.pi / 2).as_quat(scalar_first=True)
    step = Action(verb="step_back", target="counter")
    # Run a824 released the load 5 mm from its marker, 48 mm from the
    # scripted route. The next step was checking the wrong destination.
    placed = at_counter(1.0, x=x - 0.002)
    pose = (x - 0.002, 2.585, *placed.snapshot.pose[2:])
    actions.observe(
        placed.model_copy(update={"snapshot": placed.snapshot.model_copy(update={"pose": pose})}),
        1.0,
        1.0,
    )
    context = actions.context(1.0, root, quat, None)
    offer = context.resolve(step, context.revision)
    assert offer.position is not None and offer.position == pytest.approx((x, 1.86, 0))
    actions.prepare_move(step, standing(), standing(), 1.0, 0.25, 1)
    assert actions.station is not None
    np.testing.assert_allclose(actions.station.floor, offer.position)
    actions.observe(at_counter(1.02, x=x + 0.06), 1.02, 1.02)
    moved = actions.context(1.02, root, quat, None)
    with pytest.raises(ValueError, match="stable, released tote"):
        moved.resolve(step, moved.revision)


def test_retreat_after_a_slip_needs_continuous_support_and_never_awards_a_delivery() -> None:
    actions = ToteActions()
    actions.state = "interrupted"
    root = np.array([1.021, -2.066, 0.785])
    quat = Rotation.from_euler("z", -np.pi / 2).as_quat(scalar_first=True)
    choice = Action(verb="recover", target="counter")

    def record(stamp: float, **kwargs: float) -> None:
        actions.observe(at_counter(stamp, **kwargs), stamp, stamp)

    def blocked(t: float) -> str | None:
        return next(
            o.reason
            for o in actions.context(t, root, quat, None).offers
            if o.verb == "recover" and o.target == "counter"
        )

    record(1.0, support=0, grip=15)
    ctx = actions.context(1, root, quat, None)
    nearest = next(o for o in ctx.offers if o.verb == "recover")
    assert nearest.target == "counter"
    with pytest.raises(ValueError, match="release"):
        ctx.resolve(choice, ctx.revision)
    for i in range(35):
        record(1.02 + i / 50, x=-0.705)
    assert blocked(1.70)
    for i in range(20):
        record(2 + i / 50)
    # A missing interval and a dip in the measured support each reset the dwell.
    for i in range(16):
        record(2.6 + i / 50)
    assert blocked(2.91)
    record(2.92, support=1.5)
    for i in range(21):
        record(2.94 + i / 50)
    assert blocked(3.35)
    for i in range(6):
        record(3.36 + i / 50)
    ctx = actions.context(3.47, root, quat, None)
    assert ctx.resolve(choice, ctx.revision).produces == "retreated"
    actions.state = "placed"
    ctx = actions.context(3.47, root, quat, None)
    with pytest.raises(ValueError, match="stable, released"):
        ctx.resolve(Action(verb="step_back", target="counter"), ctx.revision)
    actions.state = "interrupted"
    start, neutral = standing(), standing()
    start.positions[0], start.orientations[0] = root, quat
    neutral.positions[:, 2] -= 0.77
    program = actions.prepare_move(choice, start, neutral, 3.47, 0.25, 1)
    assert program.stages[0].name == "open_grip"
    run = ProgramExecution(program, "odom", 3.47, actions.digest)
    actions.start(choice, run)
    run.state = "completed"
    assert actions.station is not None
    target = program.stages[-1].target
    measured = standing()
    measured.positions[0] = actions.station.root
    measured.orientations[0] = Rotation.from_euler("z", np.pi / 2).as_quat(scalar_first=True)
    measured.positions[4:6] = target.positions[:2]
    actions.refresh(TaskFrame.from_object(scene()).odom(measured))
    assert actions.state == "retreated"
    assert actions.current is not None and actions.current.state == "succeeded"


def test_step_back_is_a_measured_move_and_an_unsupported_drop_follows_the_object() -> None:
    actions = ToteActions()
    actions.observe(scene(), 1, 100)
    start, neutral = standing(), standing()
    neutral.positions[:, 2] -= 0.77
    step = Action(verb="step_back", target="table")
    ctx = actions.context(1, start.positions[0], start.orientations[0], None)
    offer = ctx.resolve(step, ctx.revision)
    assert offer.position == pytest.approx((0.44, 0.08, 0.0))
    assert offer.footprint and offer.footprint[0] == pytest.approx((-0.21, 0.0))
    program = actions.prepare_move(step, start, neutral, 1, 0.25, 1)
    assert [s.name for s in program.stages] == ["align"]
    run = ProgramExecution(program, "odom", 1, actions.digest)
    actions.start(step, run)
    run.state = "completed"
    actual = standing(-0.32)
    actions.refresh(actual)
    assert actions.state == "ready"
    assert actions.current is not None and actions.current.state == "succeeded"
    ctx = actions.context(1, actual.positions[0], actual.orientations[0], None)
    with pytest.raises(ValueError, match="Line up"):
        ctx.resolve(step, ctx.revision)
    assert ctx.resolve(Action(verb="approach", target="table"), ctx.revision).reason is None
    actions.state = "interrupted"
    actions.observe(scene(101, height=0.15), 2, 101)
    ctx = actions.context(2, start.positions[0], start.orientations[0], None)
    recovery = [o for o in ctx.offers if ctx.state in o.requires]
    assert len(recovery) == 1
    assert recovery[0].position == pytest.approx((-0.47, 0.08, 0.15))
    with pytest.raises(ValueError, match="Floor pickup unavailable"):
        ctx.resolve(Action(verb="recover", target="table"), ctx.revision)


@pytest.mark.parametrize("event", ["cleared", "pinch", "slip", "shift", "press"])
def test_open_fingers_can_still_press_on_a_rim(event: str) -> None:
    actions = ToteActions()
    actions.state = "interrupted"
    start, neutral = standing(), standing()
    neutral.positions[:, 2] -= 0.77
    actions.observe(scene(grip=9), 2, 100)
    action = Action(verb="recover", target="table")
    program = actions.prepare_move(action, start, neutral, 2, 0.25, 1)
    run = ProgramExecution(program, "odom", 2, actions.digest)
    actions.start(action, run)
    wrists = KeypointPoses(start.positions[4:6], start.orientations[4:6])
    program.step(
        2, wrists, settled=True, observation=Measurement.read(scene(grip=9), 2).observation
    )
    pressure = replace(Measurement.read(scene(support=25.3), 4).observation, robot_force=17.0)
    update = program.step(4, wrists, settled=True, observation=pressure)
    assert update is not None and program.phase == "clear_rim" and program.opening == 1
    old, new = (s.target for s in program.stages[:2])
    np.testing.assert_allclose(
        new.positions - old.positions, np.array([[0, 0, 0.04], [0, 0, 0.04], [0, 0, 0]])
    )
    np.testing.assert_array_equal(new.orientations, old.orientations)
    if event == "cleared":
        assert program.step(
            6, wrists, settled=True, observation=Measurement.read(scene(), 6).observation
        )
        assert program.phase == "align"
        return
    if event == "pinch":
        obs = replace(pressure, time=4.2, finger_forces=(1, 0))
    elif event == "slip":
        obs = replace(pressure, time=4.2, support_force=2)
    elif event == "shift":
        obs = replace(pressure, time=4.2, object_position=(-0.47, 0.095, 0.72))
    else:
        obs = replace(pressure, time=10)
    run.observation = obs
    run.advance(obs.time, start)
    actions.refresh(start)
    assert run.state == "cancelled"
    assert actions.current is not None and actions.current.state == "cancelled"
    assert actions.state == "interrupted"
    revision = actions.revision
    actions.refresh(start)
    assert actions.revision == revision


def far_tote(sample: KitchenObject) -> KitchenObject:
    snapshot = sample.snapshot
    body = "/apartment/tote_sage"
    contacts = tuple(
        force.model_copy(
            update={
                key: body if value == BODY else value
                for key, value in (("body_a", force.body_a), ("body_b", force.body_b))
            }
        )
        for force in snapshot.contacts
    )
    far = snapshot.model_copy(
        update={
            "entity": "tote_sage",
            "pose": (-1.94, 0.08, *snapshot.pose[2:]),
            "contacts": contacts,
        }
    )
    return sample.model_copy(update={"snapshot": far, "body_path": body})


def test_change_edges_requires_proximity_fresh_evidence_and_a_new_selection() -> None:
    actions = ToteActions()
    near, far = np.array([0, 0, 0.77]), np.array([2.65, 0, 0.77])
    north, south = np.array([1.0, 0, 0, 0]), np.array([0.0, 0, 0, 1])
    first = Action(verb="pick", target="tote_sand")
    second = Action(verb="pick", target="tote_sage")
    actions.observe(scene(), 1, 100, near)
    original = actions.context(1, near, north, None).revision
    for root in (near, (near + far) / 2, None):
        actions.observe(far_tote(scene()), 1, 100, root)
        assert actions.site == SAND and actions.revision == original
    actions.observe(far_tote(scene(99.9)), 1, 100, far)
    assert actions.site == SAND
    actions.observe(far_tote(scene()), 1, 100, far)
    menu = actions.context(1, far, south, None)
    assert actions.site == SAGE and menu.revision != original
    assert menu.resolve(second, menu.revision).position == pytest.approx((-1.94, 0.08, 0.72))
    line = menu.resolve(Action(verb="approach", target="tote_sage/table"), menu.revision)
    assert line.position == pytest.approx((-2.58, 0.08, 0.0))
    assert line.footprint and line.footprint[0] == pytest.approx((0.21, 0.0))
    assert all("counter" not in o.target for o in menu.offers)
    with pytest.raises(ValueError, match="expired"):
        menu.resolve(first, original)
    with pytest.raises(ValueError, match="unavailable"):
        menu.resolve(first, menu.revision)
    with pytest.raises(ValueError, match="another pickup"):
        actions.prepare_move(
            Action(verb="approach", target="table"), standing(), standing(), 1, 0.2, 1
        )
    with pytest.raises(ValueError, match="No matching"):
        actions.prepare_move(
            Action(verb="recover", target="tote_sage/counter"), standing(), standing(), 1, 0.2, 1
        )
    actions.observe(scene(100.12), 1.12, 100.12, far)
    with pytest.raises(ValueError, match="expired"):
        actions.fresh(1.12)
    actions.observe(scene(100.14), 1.14, 100.14, near)
    back = actions.context(1.14, near, north, None)
    assert actions.site == SAND and back.revision not in (original, menu.revision)
    assert back.resolve(first, back.revision).position == pytest.approx((-0.47, 0.08, 0.72))


def test_opposite_edge_keeps_both_grips_tilt_and_nearby_clutter_in_task_frame() -> None:
    msg = far_tote(scene(grip=9.0, drop_pad=True))
    other = NearbyBody(name="mug", position=(-1.94, 0.392, 0.78), radius_m=0.045)
    tilt = Rotation.from_euler("xyz", [0.03, -0.02, 0.04])
    snapshot = msg.snapshot.model_copy(update={"pose": (-1.95, 0.09, 0.72, *tilt.as_quat())})
    msg = msg.model_copy(update={"snapshot": snapshot, "neighbors": (other,)})
    evidence = Measurement.read(msg, 1.0, SAGE)
    obs = evidence.observation
    assert obs.finger_forces == (9, 0)
    np.testing.assert_allclose(obs.object_position, [-0.46, 0.07, 0.72])
    assert obs.object_orientation is not None
    rotation = Rotation.from_quat(obs.object_orientation, scalar_first=True)
    np.testing.assert_allclose(rotation.as_euler("xyz"), [-0.03, 0.02, 0.04], atol=1e-10)
    assert evidence.neighbors
    np.testing.assert_allclose(evidence.neighbors[0].position, [-0.47, -0.232, 0.78])
    assert "blocked by mug" in (
        evidence.blocked(TASK_OBJECT, np.array([-0.47, -0.065, 0.72])) or ""
    )
    assert evidence.blocked(TASK_OBJECT, TASK_OBJECT) is None


def test_same_measured_grasp_at_far_spawn_pins_the_load_and_reverses_the_place_axis() -> None:
    local = standing()
    actions = ToteActions()
    spawn = (-2.53, 0.08, 0, 0, 0, 0, 1)
    view = far_tote(scene()).model_copy(update={"main_pose": spawn})
    actions.observe(view, 1, 100, local.positions[0])
    entry = actions.fresh(1).frame.task(local)
    expected = TaskFrame.from_object(scene()).task(local)
    np.testing.assert_allclose(entry.positions, expected.positions, atol=1e-12)
    np.testing.assert_allclose(entry.orientations, expected.orientations)
    program = actions.prepare(local, 1)
    assert program.candidate.walk is None
    run = ProgramExecution(program, "odom", 1, actions.digest)
    actions.start(Action(verb="pick", target="tote_sage"), run)
    rev = actions.revision
    actions.observe(
        scene(100.02).model_copy(update={"main_pose": spawn}),
        1.02,
        100.02,
        np.array([2.65, 0, 0.77]),
    )
    assert actions.site == SAGE and actions.revision == rev
    assert actions.fresh(1.02).observation.time == 1
    program.index = 5
    program.waiting = True
    actions.refresh()
    raised = far_tote(scene(100.04, grip=15, support=0, height=0.8))
    actions.observe(
        raised.model_copy(update={"main_pose": spawn}), 1.04, 100.04, local.positions[0]
    )
    menu = actions.context(1.04, local.positions[0], local.orientations[0], None)
    with pytest.raises(ValueError, match="another pickup"):
        actions.start(Action(verb="place", target="source"), run)
    goal = Action(verb="place", target="tote_sage/table_left")
    assert menu.resolve(goal, menu.revision).position == pytest.approx((-1.94, 0.225, 0.72))
    deeper = Action(verb="place", target="tote_sage/table_left_away50")
    assert menu.resolve(deeper, menu.revision).position == pytest.approx((-1.89, 0.225, 0.72))
    actions.start(goal, run)
    np.testing.assert_allclose(actions.destination, [-0.47, -0.065, 0.72])


def test_recovery_can_withdraw_from_the_forward_reach_at_the_far_edge() -> None:
    actions = ToteActions()
    quat = np.array([1.0, 0, 0, 0])
    view = far_tote(scene(grip=9)).model_copy(update={"main_pose": (-2.53, 0.08, 0, 0, 0, 0, 1)})
    root = np.array([0.14, 0.04, 0.77])
    actions.observe(view, 1, 100, root)
    actions.state = "interrupted"
    recover = Action(verb="recover", target="tote_sage/table")
    ctx = actions.context(1, root, quat, None)
    ctx.resolve(recover, ctx.revision)
    with pytest.raises(ValueError, match="stacked"):
        actions.context(1, np.array([0, -0.3, 0.77]), quat, None).resolve(recover, ctx.revision)


def test_prior_candidate_cannot_be_retargeted_to_a_depth_row() -> None:
    actions = ToteActions()
    actions.candidate = actions.candidate.model_copy(update={"table_reach_fraction": None})
    actions.observe(scene(), 1, 100)
    ctx = actions.context(1, np.array([0.0, 0.0, 0.77]), np.array([1.0, 0.0, 0.0, 0.0]), None)
    assert len([o for o in ctx.offers if o.region]) == 15
    with pytest.raises(ValueError, match="unavailable"):
        ctx.resolve(Action(verb="place", target="table_left_near50"), ctx.revision)


@pytest.mark.parametrize("event", ["resume", "lost", "stale", "gap"])
def test_choice_wait_preserves_motion_budget_and_contact_watchdogs(event: str) -> None:
    actions = ToteActions()
    actions.observe(scene(), 1, 100)
    start = KeypointPoses(np.zeros((6, 3)), np.tile([1.0, 0, 0, 0], (6, 1)))
    program = actions.prepare(start, 1)
    run = ProgramExecution(program, "odom", 1, actions.digest)
    actions.start(Action(verb="pick", target="tote_sand"), run)
    program.index = 5
    program.reference_end = 1.0
    lifted = Measurement.read(scene(grip=12, support=0, height=0.86), 1.0).observation
    for tick in range(3301):
        now = 1.0 + tick * 0.02
        run.observation = replace(lifted, time=now)
        assert run.advance(now, start) is None
    actions.refresh()
    assert run.running and program.waiting and not program.opening
    assert actions.state == "lifted"
    assert run.status(67.0)["elapsed_s"] == 66
    assert 64 < run.choice_seconds <= 66

    if event == "resume":
        actions.start(Action(verb="place", target="table_center"), run)
        run.observation = replace(lifted, time=67.02)
        assert run.advance(67.02, start) is not None
        assert run.running and not program.waiting and not program.opening
        assert program.phase == "carry"
        return
    if event == "lost":
        for i in range(1, 51):
            now = 67.0 + i * 0.02
            run.observation = replace(lifted, time=now, finger_forces=(0.0, 12.0))
            assert run.advance(now, start) is None
        assert run.reason and "Lost bilateral" in run.reason
    elif event == "stale":
        run.observation = None
        run.advance(67.02, start)
        assert run.reason and "fresh" in run.reason
    else:
        run.advance(67.2, start)
        assert run.reason and "clock" in run.reason
    actions.refresh()
    assert run.state == "cancelled" and actions.state == "interrupted"
    assert not program.opening


@pytest.mark.parametrize(
    "event", ["released", "grip", "unverified", "moved", "clutter", "unsupported"]
)
def test_rotated_placement_allows_clear_retreat_without_authorising_another_grasp(
    event: str,
) -> None:
    actions = ToteActions()
    actions.state = "ready" if event == "unverified" else "set_down"
    actions.destination = TASK_OBJECT.copy()
    actions.destination_quat = np.array([1.0, 0, 0, 0])
    obj = scene(grip=9 if event == "grip" else 0, support=0 if event == "unsupported" else 8)
    pos = (-0.47, 0.03 if event == "moved" else 0.08, 0.72)
    quat = Rotation.from_euler("z", -0.123).as_quat()
    snapshot = obj.snapshot.model_copy(update={"pose": (*pos, *quat)})
    obj = obj.model_copy(update={"snapshot": snapshot})
    if event == "clutter":
        mug = NearbyBody(name="mug", position=(-0.47, 0.245, 0.82), radius_m=0.045)
        obj = obj.model_copy(update={"neighbors": (mug,)})
    actions.observe(obj, 1, 100)
    start = standing()
    ctx = actions.context(1, start.positions[0], start.orientations[0], None)
    retreat = Action(verb="step_back", target="table")
    with pytest.raises(ValueError):
        ctx.resolve(Action(verb="pick", target="tote_sand"), ctx.revision)
    if event == "released":
        with pytest.raises(ValueError, match="rotated 7.0"):
            ctx.resolve(Action(verb="approach", target="table"), ctx.revision)
        assert ctx.resolve(retreat, ctx.revision).reason is None
    else:
        with pytest.raises(ValueError):
            ctx.resolve(retreat, ctx.revision)


def lifted_tote() -> tuple[KitchenActions, ProgramExecution]:
    kitchen = KitchenActions(None, MODEL_DIR)
    area = kitchen.totes
    area.observe(scene(), 1, 100)
    start = standing()
    program = area.prepare(start, 1)
    run = ProgramExecution(program, "odom", 1, area.digest)
    kitchen.start(Action(verb="pick", target=SAND.tote), run)
    program.index = next(i for i, stage in enumerate(program.stages) if stage.name == "lift")
    program.reference_end = 0.5
    assert kitchen.check_drive(True, 1, 0.1) and not kitchen.begin_walk()
    for i in range(13):
        t = 1 + (i + 1) / 50
        area.observe(scene(99 + t, grip=15, support=0, height=0.82), t, 99 + t)
        run.observation = area.fresh(t).observation
        assert run.advance(t, start) is None
        area.refresh()
    assert area.state == "lifted" and run.running and program.waiting
    assert kitchen.carry is program and not kitchen.unloaded
    return kitchen, run


@pytest.mark.parametrize("event", ["pad", "support", "bounce", "roll", "gap", "invalid"])
def test_tote_drop_returns_both_tins_only_after_continuous_separation(event: str) -> None:
    kitchen, run = lifted_tote()
    area = kitchen.totes
    receipt = area.current
    assert receipt and receipt.state == "succeeded"
    before = area.revision
    assert kitchen.check_drive(False, 1.26, 0.1) is None
    assert kitchen.check_drive(True, 1.28, 0.1) is None and kitchen.begin_walk()
    assert area.revision != before and run.running and not run.program.opening
    # Loss on just one rim cancels the hold without rewriting the lift receipt.
    for i in range(10):
        t = 1.28 + i / 50
        area.observe(scene(99 + t, grip=15, height=0.82, support=0, drop_pad=True), t, 99 + t)
        run.observation = area.fresh(t).observation
        run.advance(t, standing())
        area.refresh()
    assert not run.running and area.current == receipt and not run.program.opening
    assert area.possession and area.possession.state == "unconfirmed"
    assert area.possession.gripper == "both" and area.possession.grip_n == 0
    assert "Lost bilateral" in area.possession.detail
    assert kitchen.check_drive(True, 1.46, 0.1)
    revision = area.revision

    def observe(t: float, issue: str = "") -> None:
        stamp = t + 99
        tote = scene(
            stamp, support=0 if issue == "support" else 8.3, grip=1 if issue == "pad" else 0
        )
        # 8a54: the tote lay on its side at the other end of the aisle.
        pose = (-1.375, 1.759, 0.0948, *Rotation.from_euler("x", 90, degrees=True).as_quat())
        velocity = (0, 0, 0.04 if issue == "bounce" else 0, 0.2 if issue == "roll" else 0, 0, 0)
        snapshot = tote.snapshot.model_copy(update={"pose": pose, "velocity": velocity})
        tote = tote.model_copy(
            update={
                "main_pose": (0, 0, 0, 0, 0, 0, 1),
                "snapshot": snapshot,
                "size": (0.4, 0.2, 0.15) if issue == "invalid" else tote.size,
            }
        )
        objects = (tin_sample(RIGHT, stamp), tin_sample(LEFT, stamp), tote)
        kitchen.observe_frame(KitchenFrame(objects=objects), t, stamp, EDGE.root)

    for i in range(22):
        observe(1.5 + i / 50)
    if event != "gap":
        observe(1.94, event)
    start = 2 if event == "gap" else 1.96
    for i in range(23):
        observe(start + i / 50)
        assert not kitchen.unloaded and kitchen.active is area
        assert kitchen.check_drive(True, start + i / 50, 0.1)
    now = start + 0.46
    observe(now)
    assert kitchen.unloaded and kitchen.active is kitchen.tins
    assert kitchen.check_drive(True, now, 0.1) == "Release drive before walking"
    assert kitchen.check_drive(False, now, 0.1) is None
    assert kitchen.check_drive(True, now, 0.1) is None
    menu = kitchen.context(now, EDGE.root, QUAT, None)
    assert menu.current == receipt and menu.possession and menu.possession.pickup == receipt
    assert menu.possession.state == "lost" and "floor" in menu.possession.detail
    assert menu.possession.observed_at < 1.5
    assert menu.revision != revision and menu.state == "ready"
    assert [o.target for o in menu.offers if o.verb == "pick" and not o.reason] == [
        RIGHT.name,
        LEFT.name,
    ]
    with pytest.raises(ValueError, match="expired"):
        menu.resolve(Action(verb="place", target="source"), before)
    assert not any(o.verb == "recover" for o in menu.offers)


def test_floor_tote_blocks_only_a_step_across_it() -> None:
    kitchen = KitchenActions(None, MODEL_DIR)
    for i in range(26):
        t = i / 50
        stamp = 100 + t
        tote = scene(stamp, height=0.0)
        snapshot = tote.snapshot.model_copy(update={"pose": (-1.30, 0.81, 0, 0, 0, 0, 1)})
        tote = tote.model_copy(update={"main_pose": (0, 0, 0, 0, 0, 0, 1), "snapshot": snapshot})
        frame = KitchenFrame(objects=(tote, tin_sample(LEFT, stamp), tin_sample(RIGHT, stamp)))
        kitchen.observe_frame(frame, t, stamp, EDGE.root)
    menu = kitchen.context(0.5, EDGE.root, QUAT, None)
    assert kitchen.active is kitchen.tins and kitchen.unloaded and not menu.drive_reason
    with pytest.raises(ValueError, match="Step clear"):
        menu.resolve(Action(verb="pick", target=RIGHT.name), menu.revision)
    assert all(o.reason for o in menu.offers)


def test_raising_a_tote_adds_reach_in_the_new_heading_to_both_hands() -> None:
    kitchen, _ = lifted_tote()
    assert kitchen.begin_walk()
    start = standing()
    anchor = GlobalReference(
        start, np.zeros(3), Rotation.from_euler("z", -np.pi / 2).as_quat(scalar_first=True)
    )
    # At the counter the simulated pads slide out to their tips if the
    # reach grows by only 32 mm over the 180 mm rise. Both hands should
    # gain 5 to 6 cm in the new heading and retain the same separation.
    initial = start.positions[4:].copy()
    for i in range(200):
        t = 1.28 + i * 0.02
        height = 0.82 + anchor.local_positions[4, 2] - initial[0, 2]
        frame = scene(99 + t, height=height, grip=15, support=0)
        snapshot = frame.snapshot.model_copy(update={"pose": (-1.0, 1.94, height, 0, 0, 0, 1)})
        kitchen.observe(
            frame.model_copy(update={"snapshot": snapshot}), t, 99 + t, start.positions[0]
        )
        kitchen.drive(anchor, np.zeros(3), 0.02)
    delta = anchor.local_positions[4:] - initial
    np.testing.assert_allclose(delta[0], delta[1], atol=1e-10)
    assert delta[0, 0] == pytest.approx(0.058, abs=0.005)
    np.testing.assert_allclose(delta[0, 1:], [0.0, 0.18], atol=0.001)


def test_manual_tote_place_keeps_one_marker_across_the_old_two_centimetre_boundary() -> None:
    kitchen, run = lifted_tote()
    assert kitchen.begin_walk()
    pose = standing()
    markers = []
    for i, y in enumerate((0.089, 0.091, 0.096), start=1):
        now = 1.26 + i / 50
        measured = scene(99 + now, height=0.82, grip=15, support=0)
        snapshot = measured.snapshot.model_copy(update={"pose": (-0.47, y, 0.82, 0, 0, 0, 1)})
        kitchen.observe(
            measured.model_copy(update={"snapshot": snapshot}), now, 99 + now, pose.positions[0]
        )
        menu = kitchen.context(now, pose.positions[0], pose.orientations[0], None)
        (offer,) = menu.offers
        assert offer.verb == "place" and not offer.reason
        assert offer.position is not None
        markers.append(offer)
        position = kitchen.totes.fresh(now).observation.object_position
        assert np.linalg.norm(np.subtract(offer.position[:2], position[:2])) < 0.007
    assert len({marker.target for marker in markers}) == 1
    assert markers[0].position == markers[-1].position
    assert run.program.waiting


@pytest.mark.parametrize(
    ("point", "heading", "expected_xy"),
    [
        ((-0.92, 2.55, 1.0005), -85, (-0.0099, -0.0297)),
        ((-0.92, 2.55, 1.0005), -45, (0.0, 0.0)),
        ((-0.92, 2.55, 1.0725), -90, (0.0, 0.0)),
        ((-0.47, 0.08, 0.808), -90, (0.0, 0.0)),
    ],
)
def test_manual_tote_place_predicts_only_the_calibrated_counter_drop(
    point: tuple[float, float, float], heading: int, expected_xy: tuple[float, float]
) -> None:
    kitchen, run = lifted_tote()
    assert kitchen.begin_walk()
    pose = standing()
    measured = scene(100.28, height=point[2], grip=15, support=0)
    orientation = Rotation.from_euler("z", heading, degrees=True).as_quat()
    snapshot = measured.snapshot.model_copy(update={"pose": (*point, *orientation)})
    kitchen.observe(
        measured.model_copy(update={"snapshot": snapshot}), 1.28, 100.28, pose.positions[0]
    )
    menu = kitchen.context(1.28, pose.positions[0], pose.orientations[0], None)
    (landing,) = menu.offers
    assert landing.position and not landing.reason
    assert menu.detail == f"Sand tote held · {landing.object_name}"
    kitchen.start(landing, run, previous=pose)
    hold, hover, place, *_ = run.program.stages
    assert hover.name == "preplace"
    for stage in (hover, place):
        # Both wrists move together. The reviewed point and the torso
        # stay put, including for a rotated approach or the other surface.
        shift = stage.target.positions - hold.target.positions
        np.testing.assert_allclose(shift[:2, :2], [expected_xy] * 2, atol=1e-8)
        np.testing.assert_array_equal(shift[2], np.zeros(3))
        assert stage.object_goal is not None
        np.testing.assert_allclose(stage.object_goal.positions[0, :2], point[:2])
    np.testing.assert_allclose(kitchen.totes.destination, landing.position)
    assert not run.program.opening


def test_walk_invalidates_the_table_plan_and_binds_the_new_landing() -> None:
    kitchen, run = lifted_tote()
    area = kitchen.totes
    start = standing()
    previous = start.positions.copy()
    pickup = kitchen.context(1.26, previous[0], start.orientations[0], None)
    source = Action(verb="place", target="source")
    assert pickup.resolve(source, pickup.revision)
    assert kitchen.begin_walk()
    here = kitchen.context(1.26, previous[0], start.orientations[0], None)
    with pytest.raises(ValueError, match="expired"):
        here.resolve(source, pickup.revision)
    assert len(here.offers) == 1
    landing = here.offers[0]
    assert landing.verb == "place" and landing.label == "Place here" and not landing.reason
    assert here.possession and here.possession.pickup == pickup.current
    # A cached click cannot initiate the scripted walk, put the load back
    # at source, or place onto a different patch after a sidestep.
    for stale in (source, Action(verb="carry", target="counter")):
        with pytest.raises(ValueError):
            kitchen.start(stale, run, previous=start)
    assert run.running and run.program.waiting
    moved = scene(100.28, height=0.82, grip=15, support=0)
    snapshot = moved.snapshot.model_copy(update={"pose": (-0.47, 0.0, 0.82, 0, 0, 0, 1)})
    kitchen.observe(moved.model_copy(update={"snapshot": snapshot}), 1.28, 100.28, previous[0])
    now = kitchen.context(1.28, previous[0], start.orientations[0], None)
    assert now.offers[0].target != landing.target
    with pytest.raises(ValueError, match="moved"):
        kitchen.start(landing, run, previous=start)
    assert run.program.waiting
    kitchen.start(now.offers[0], run, previous=start)
    assert run.running and not run.program.waiting and not run.program.opening
    assert all(s.name not in ("walk", "lift") for s in run.program.stages)
    np.testing.assert_array_equal(start.positions, previous)
    assert kitchen.drive_reason
    assert now.offers[0].position is not None
    np.testing.assert_allclose(area.destination, now.offers[0].position)


def test_missing_tote_retires_its_marker_and_selection_until_a_fresh_observation() -> None:
    kitchen = KitchenActions(None, MODEL_DIR)
    root, quat = np.array([0.0, 0.0, 0.77]), np.array([1.0, 0.0, 0.0, 0.0])
    pick = Action(verb="pick", target=SAND.tote)
    kitchen.observe_frame(KitchenFrame(objects=(scene(),)), 1, 100, root)
    before = kitchen.context(1, root, quat, None)
    before.resolve(pick, before.revision)
    partial = KitchenFrame(objects=(tin_sample(LEFT, 100.02),))
    kitchen.observe_frame(partial, 1.02, 100.02, root)
    missing = kitchen.context(1.02, root, quat, None)
    assert all(o.target != SAND.tote for o in missing.objects)
    assert all(o.reason and o.position is None for o in missing.offers)
    kitchen.observe_frame(KitchenFrame(objects=(scene(100.04),)), 1.04, 100.04, root)
    returned = kitchen.context(1.04, root, quat, None)
    with pytest.raises(ValueError, match="expired"):
        returned.resolve(pick, before.revision)
    returned.resolve(pick, returned.revision)


def test_missing_item_cannot_borrow_a_grasp_from_the_previous_frame() -> None:
    kitchen = KitchenActions(None, MODEL_DIR)
    for i in range(27):
        t = i * 0.02
        frame = KitchenFrame(objects=tuple(tin_sample(tin, t) for tin in (LEFT, RIGHT)))
        kitchen.observe_frame(frame, t, t, EDGE.root)
    pick = Action(verb="pick", target=RIGHT.name)
    before = kitchen.context(0.52, EDGE.root, QUAT, None)
    before.resolve(pick, before.revision)
    # The last good observation is just one tick old, but the newer
    # observation explicitly lacks the target.
    partial = KitchenFrame(objects=(tin_sample(LEFT, 0.54),))
    kitchen.observe_frame(partial, 0.54, 0.54, EDGE.root)
    menu = kitchen.context(0.54, EDGE.root, QUAT, None)
    assert all(o.target != RIGHT.name for o in menu.objects)
    assert menu.revision != before.revision
    with pytest.raises(ValueError, match="missing|unavailable"):
        menu.resolve(pick, menu.revision)
    # Reacquisition must establish stability again before either hand moves.
    for i in range(28, 57):
        t = i * 0.02
        frame = KitchenFrame(objects=tuple(tin_sample(tin, t) for tin in (LEFT, RIGHT)))
        kitchen.observe_frame(frame, t, t, EDGE.root)
        if i == 28:
            menu = kitchen.context(t, EDGE.root, QUAT, None)
            assert all(o.reason for o in menu.offers if o.target == RIGHT.name and o.verb == "pick")
    fresh = kitchen.context(1.12, EDGE.root, QUAT, None)
    fresh.resolve(pick, fresh.revision)
    with pytest.raises(ValueError, match="expired"):
        fresh.resolve(pick, before.revision)


def test_pickup_follows_a_tote_moved_beyond_the_original_grid() -> None:
    actions = ToteActions()
    measured = scene()
    sample = measured.snapshot.model_copy(update={"pose": (-0.56, 0.02, 0.72, 0, 0, 0, 1)})
    actions.observe(measured.model_copy(update={"snapshot": sample}), 1, 100)
    start = standing()
    menu = actions.context(1, start.positions[0], start.orientations[0], None)
    offer = menu.resolve(Action(verb="approach", target="table"), menu.revision)
    assert offer.position == pytest.approx((0.12, 0.02, 0.0))
    aligned = standing()
    aligned.positions[:, 1] += 0.06
    aligned_menu = actions.context(1, aligned.positions[0], aligned.orientations[0], None)
    pick = aligned_menu.resolve(Action(verb="pick", target=SAND.tote), aligned_menu.revision)
    assert pick.position == pytest.approx(sample.pose[:3])
    program = actions.prepare(aligned, 1)
    assert not any(stage.name == "walk" for stage in program.stages)
    assert not any(o.verb == "carry" and not o.reason for o in aligned_menu.offers)


@pytest.mark.parametrize("state", ["placed", "set_down"])
def test_after_release_align_at_the_current_surface_before_reaching_again(state: str) -> None:
    actions = ToteActions()
    actions.state = state
    x = -1.14
    spawn = (x, 1.88, 0.0, *Rotation.from_euler("z", np.pi / 2).as_quat())
    actions.observe(at_counter(100, x=x).model_copy(update={"main_pose": spawn}), 1, 100)
    start = standing()
    menu = actions.context(1, start.positions[0], start.orientations[0], None)
    # A release can leave both arms extended over the rim. Retire that pose
    # with a separately requested action before offering the next pickup.
    pick = Action(verb="pick", target=SAND.tote)
    with pytest.raises(ValueError, match="Requires"):
        menu.resolve(pick, menu.revision)
    align = menu.resolve(Action(verb="approach", target="counter"), menu.revision)
    assert align.position == pytest.approx((x, 1.88, 0))
    neutral = standing()
    neutral.positions[:, 2] -= 0.77
    program = actions.prepare_move(align, start, neutral, 1, 0.25, 1)
    run = ProgramExecution(program, "odom", 1, actions.digest)
    actions.start(align, run)
    run.state = "completed"
    actions.refresh(start)
    fresh = actions.context(1, start.positions[0], start.orientations[0], None)
    assert fresh.resolve(pick, fresh.revision).position == pytest.approx((x, 2.547, 0.913))
    with pytest.raises(ValueError, match="expired"):
        fresh.resolve(pick, menu.revision)


@pytest.mark.parametrize("state", ["ready", "delivered", "retreated"])
def test_counter_pick_uses_the_current_rims_without_replaying_the_route(state: str) -> None:
    actions = ToteActions()
    actions.state = state
    x = -1.14
    sample = at_counter(100, x=x)
    # Odom origin at the new stance facing the counter.
    spawn = (x, 1.88, 0.0, *Rotation.from_euler("z", np.pi / 2).as_quat())
    actions.observe(sample.model_copy(update={"main_pose": spawn}), 1, 100)
    measured = actions.fresh(1)
    assert measured.surface
    # Copying a measurement across a process boundary must leave the
    # current approach unchanged.
    actions.latest = replace(measured, surface=replace(measured.surface))
    start = standing()
    menu = actions.context(1, start.positions[0], start.orientations[0], None)
    pick = menu.resolve(Action(verb="pick", target=SAND.tote), menu.revision)
    assert pick.via == Action(verb="approach", target="counter")
    assert pick.position == pytest.approx(sample.snapshot.pose[:3])
    assert actions.fresh(1).observation.clearance == pytest.approx(0.0005)
    program = actions.prepare(start, 1)
    assert not any(stage.name == "walk" for stage in program.stages)
    lower = next(stage.target for stage in program.stages if stage.name == "lower")
    assert lower.positions[:2, 0] == pytest.approx(
        [x - actions.candidate.half_width, x + actions.candidate.half_width]
    )
    assert lower.positions[:2, 2] == pytest.approx([0.913 + actions.candidate.grasp_height] * 2)
    assert lower.positions[2, 2] < 0.88
    assert not any(o.verb == "carry" or o.region == "pickup_table" for o in menu.offers)


def test_tote_too_deep_for_an_approach_does_not_authorize_contact() -> None:
    actions = ToteActions()
    measured = scene()
    sample = measured.snapshot.model_copy(update={"pose": (-1.10, 0.0, 0.72, 0, 0, 0, 1)})
    actions.observe(measured.model_copy(update={"snapshot": sample}), 1, 100)
    start = standing()
    menu = actions.context(1, start.positions[0], start.orientations[0], None)
    with pytest.raises(ValueError, match="reach"):
        menu.resolve(Action(verb="pick", target=SAND.tote), menu.revision)
    with pytest.raises(ValueError, match="reach"):
        actions.prepare(start, 1)
    align = next(o for o in menu.offers if o.verb == "approach")
    assert align.reason and align.position is None and align.distance_m is None


def counter_item(stamp: float, name: str, x: float = -1.14) -> KitchenObject:
    sample = at_counter(stamp, x=x)
    path = f"/apartment/{name}"
    contacts = tuple(
        force.model_copy(
            update={field: path for field in ("body_a", "body_b") if getattr(force, field) == BODY}
        )
        for force in sample.snapshot.contacts
    )
    return sample.model_copy(
        update={
            "body_path": path,
            "snapshot": sample.snapshot.model_copy(update={"entity": name, "contacts": contacts}),
            "main_pose": (0, 0, 0, 0, 0, 0, 1),
        }
    )


@pytest.mark.parametrize("reverse", [True, False])
@pytest.mark.parametrize("name", ["tote_sand", "tote_sage", "tote_stack_lower"])
def test_focus_follows_the_observed_tote_across_surfaces_and_frame_order(
    name: str, reverse: bool
) -> None:
    kitchen = KitchenActions(None, MODEL_DIR)
    facing = Rotation.from_euler("z", np.pi / 2).as_quat(scalar_first=True)
    robot = np.array([-1.14, 1.88, 0.77])
    initial = "tote_sage" if name == "tote_sand" else "tote_sand"
    waypoints = (np.array([-2.53 if initial == "tote_sage" else 0.12, 0.08, 0.77]), robot)
    for i, root in enumerate(waypoints):
        item = counter_item(100.0 + i, name)
        other = scene(100.0 + i).model_copy(update={"main_pose": item.main_pose})
        if initial == "tote_sage":
            other = far_tote(other)
        frame = KitchenFrame(objects=(other, item) if reverse else (item, other))
        kitchen.observe_frame(frame, 1.0 + i, 100.0 + i, root)
        if i == 0:
            assert kitchen.totes.site.tote == initial
            original = kitchen.totes.revision
    context = kitchen.context(2, robot, facing, None)
    assert kitchen.totes.site.tote == name and context.revision != original
    pick = context.resolve(Action(verb="pick", target=name), context.revision)
    assert pick.position == pytest.approx(item.snapshot.pose[:3])
    assert {o.target for o in context.objects} == {name, initial}
    assert not any(o.verb == "carry" or o.region for o in context.offers)
    assert pick.via is not None
    align = context.resolve(pick.via, context.revision)
    assert align.position == pytest.approx((-1.14, 1.88, 0.0))
    pose = standing()
    rot = Rotation.from_euler("z", np.pi / 2)
    start = KeypointPoses(
        rot.apply(pose.positions) + np.array([*robot[:2], 0]), np.tile(facing, (6, 1))
    )
    program = kitchen.totes.prepare(start, 2)
    lower = next(stage.target for stage in program.stages if stage.name == "lower")
    world = kitchen.totes.fresh(2).frame.odom(lower)
    assert world.positions[:, 0] == pytest.approx([-1.2325, -1.0475, -1.14])


def test_a_same_size_box_without_the_authored_rim_profile_is_not_a_tote() -> None:
    kitchen = KitchenActions(None, MODEL_DIR)
    box = counter_item(100, "plain_box")
    root = np.array([-1.14, 1.88, 0.77])
    kitchen.observe_frame(KitchenFrame(objects=(box,)), 1, 100, root)
    menu = kitchen.context(1, root, np.array([1.0, 0, 0, 0]), None)
    assert not menu.objects and not any(o.reason is None for o in menu.offers)


def test_initial_approach_is_not_a_marker_at_the_recorded_spawn() -> None:
    actions = ToteActions()
    pose = standing()
    menu = actions.context(1, pose.positions[0], pose.orientations[0], None)
    for offer in menu.offers:
        if offer.verb in ("pick", "approach"):
            assert offer.reason and offer.position is None and offer.distance_m is None


def test_pickup_does_not_preselect_the_apartment_crossing() -> None:
    actions = ToteActions()
    actions.observe(scene(), 1, 100)
    program = actions.prepare(standing(), 1)
    assert actions.candidate.walk is not None
    assert program.candidate.walk is None
    assert program.stages[-1].name == "lift"
    assert program.stop_after == "lift"
    kitchen, run = lifted_tote()
    assert run.program.waiting
    kitchen.start(Action(verb="carry", target="counter"), run)
    assert any(stage.name == "walk" for stage in run.program.stages)


def test_no_manual_landing_is_drawn_between_worktops() -> None:
    kitchen, run = lifted_tote()
    assert kitchen.begin_walk()
    pose = standing()
    frame = scene(100.28, height=0.82, grip=15, support=0)
    snapshot = frame.snapshot.model_copy(update={"pose": (-0.47, 1.0, 0.82, 0, 0, 0, 1)})
    kitchen.observe(
        frame.model_copy(update={"snapshot": snapshot}), 1.28, 100.28, pose.positions[0]
    )
    menu = kitchen.context(1.28, pose.positions[0], pose.orientations[0], None)
    (spot,) = menu.offers
    assert spot.position is None and spot.reason == "Move over a clear work surface"
    with pytest.raises(ValueError, match="work surface"):
        kitchen.start(spot, run, previous=pose)
    assert run.program.waiting


def test_choose_nearest_valid_tote_before_applying_hysteresis() -> None:
    kitchen = KitchenActions(None, MODEL_DIR)
    # Equidistant neighbours must not gain the 10 cm hysteresis of an
    # established selection until the nearest one has actually won.
    far = counter_item(100.0, "tote_sage", x=-0.80)
    near = counter_item(100.0, "tote_stack_lower", x=-1.24)
    robot = np.array([-1.085, 1.88, 0.77])
    kitchen.observe_frame(KitchenFrame(objects=(far, near)), 1, 100, robot)
    assert kitchen.totes.site.tote == "tote_stack_lower"
    switched = kitchen.totes.revision
    kitchen.observe_frame(
        KitchenFrame(
            objects=(
                counter_item(100.1, "tote_stack_lower", x=-1.24),
                counter_item(100.1, "tote_sage", x=-0.80),
            )
        ),
        1.1,
        100.1,
        np.array([-0.96, 1.88, 0.77]),
    )
    assert kitchen.totes.revision == switched


def test_far_table_identity_does_not_mirror_counter_retreat() -> None:
    actions = ToteActions()
    robot = np.array([-1.14, 1.88, 0.77])
    obj = counter_item(100.0, "tote_sage")
    actions.observe(obj, 1, 100, robot)
    assert actions.site == SAGE
    actions.state = "placed"
    actions.destination = SAGE.in_task(np.array(obj.snapshot.pose[:3]))
    actions.destination_quat = Rotation.from_euler("z", -np.pi / 2).as_quat(scalar_first=True)
    menu = actions.context(
        1, robot, Rotation.from_euler("z", np.pi / 2).as_quat(scalar_first=True), None
    )
    retreat = menu.resolve(Action(verb="step_back", target="tote_sage/counter"), menu.revision)
    assert retreat.position == pytest.approx((-1.14, 1.86, 0.0))


def test_high_withdrawal_clears_the_rim_before_turning_the_wrists() -> None:
    station = Station(np.array([-0.91, 1.86, 0.77]), np.pi / 2, True)
    start = standing()
    start.positions[1] = [-0.91, 2.14, 0.82]
    start.positions[4:] = [[-1.0, 2.44, 1.19], [-0.82, 2.44, 1.19]]
    up, pull, back, fold, align = station.move(start, standing(), 0.25, 1.0, rim_height=1.0625)
    assert up.name == pull.name == back.name == fold.name == "withdraw"
    assert align.name == "align"
    np.testing.assert_allclose(up.target.positions[:2, :2], start.positions[4:, :2])
    np.testing.assert_allclose(pull.target.orientations, up.target.orientations)
    np.testing.assert_allclose(pull.target.positions[2], up.target.positions[2])
    assert np.all(pull.target.positions[:2, 1] < up.target.positions[:2, 1] - 0.15)
    assert np.all(pull.target.positions[:2, 2] >= 1.34)
    assert pull.target.positions[2, 1] > fold.target.positions[2, 1]
    np.testing.assert_allclose(back.target.orientations, pull.target.orientations)
    np.testing.assert_allclose(back.target.positions[2, :2], fold.target.positions[2, :2])
    delta = back.target.positions - pull.target.positions
    np.testing.assert_allclose(delta, np.tile([0, -0.28, 0], (3, 1)), atol=1e-8)


def test_retreat_at_near_rim_preserves_hand_extension_while_stepping_back() -> None:
    station = Station(np.array([-0.91, 1.86, 0.77]), np.pi / 2, True)
    start = standing()
    start.positions[1] = [-0.91, 2.08, 0.82]
    start.positions[4:] = [[-1.0, 2.30, 1.35], [-0.82, 2.27, 1.35]]
    back, fold, align = station.move(start, standing(), 0.25, 1.0, rim_height=1.06)
    assert back.name == fold.name == "withdraw"
    assert align.name == "align"
    np.testing.assert_allclose(back.target.orientations, start.orientations[[4, 5, 1]])
    np.testing.assert_allclose(
        back.target.positions[:2] - back.target.positions[2],
        start.positions[4:] - start.positions[1],
    )


@pytest.mark.parametrize(("shortfall", "step_again"), [(0.01, False), (0.08, True)])
def test_reach_rechecks_the_measured_feet(shortfall: float, step_again: bool) -> None:
    actions = ToteActions()
    actions.observe(scene(), 1, 100)
    start = standing()
    program = actions.prepare(start, 1)
    program.index = next(i for i, s in enumerate(program.stages) if s.name == "approach")
    program.goal = program.stages[program.index].target
    steps = program.candidate.pickup_steps
    assert steps
    stance = steps.stance(program.goal)
    start.positions[2:4, :2] = stance.targets - shortfall * stance.forward
    program.correct(1.0, start)
    update = program.step(
        1.0,
        KeypointPoses(start.positions[4:], start.orientations[4:]),
        settled=True,
        observation=actions.fresh(1).observation,
    )
    assert update and program.phase == "reach"
    assert (update.walk is steps) == step_again


def test_high_support_reach_keeps_the_same_physical_grasp() -> None:
    candidate = ToteActions().candidate.for_table()
    initial = KeypointPoses(np.zeros((6, 3)), np.tile([1.0, 0.0, 0.0, 0.0], (6, 1)))
    approach = RimApproach(0.0, False, 0.2)
    for height, expected in ((0.71, 0.0), (0.90, 0.168)):
        load = KeypointPoses(np.array([[0.0, 0.0, height]]), np.array([[1.0, 0.0, 0.0, 0.0]]))
        original = pickup_stages(candidate, initial, load, approach=approach)
        changed = pickup_stages(
            candidate.model_copy(update={"reach_pitch_rad_per_m": 1.0}),
            initial,
            load,
            approach=approach,
        )
        for a, b in zip(original, changed, strict=True):
            np.testing.assert_array_equal(a.target.positions, b.target.positions)
            np.testing.assert_array_equal(a.target.orientations[:2], b.target.orientations[:2])
            qa = Rotation.from_quat(a.target.orientations[2], scalar_first=True)
            qb = Rotation.from_quat(b.target.orientations[2], scalar_first=True)
            assert (qa.inv() * qb).magnitude() == pytest.approx(
                expected if a.name != "raise" else 0.0
            )
