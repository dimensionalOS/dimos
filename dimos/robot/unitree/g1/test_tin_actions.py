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

from dataclasses import replace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.control.holosoma.models import MODEL_DIR
from dimos.control.holosoma.policy import FloatArray, KeypointPoses
from dimos.control.holosoma.reference import GlobalReference
from dimos.robot.unitree.g1.kitchen_actions import KitchenActions
from dimos.robot.unitree.g1.manipulation import ObjectObservation, ProgramExecution
from dimos.robot.unitree.g1.tin_actions import TinActions
from dimos.robot.unitree.g1.tin_program import AWAY, EDGE, LEFT, RIGHT, Tin, TinTransfer
from dimos.robot.unitree.g1.tote_walk import PickupSteps, PlantedFeet
from dimos.sim2.contacts import ContactForce, ContactSnapshot
from dimos.simulation.scenes.kitchen_living.observations import (
    KitchenFrame,
    KitchenObject,
    NearbyBody,
)
from dimos.spec.actions import Action

QUAT = Rotation.from_euler("z", -np.pi / 2).as_quat(scalar_first=True)
RIGHT_ACTION = Action(verb="slide", target=RIGHT.name)


def tin_sample(
    tin: Tin,
    stamp: float,
    *,
    shift: float = 0.0,
    hand: str = "",
    support: float = 1.86,
    lift: float = 0.0,
    pinch: bool = False,
    finger_force: float = 4.2,
    tilt: float = 0.0,
    clutter: bool = False,
    position: tuple[float, float, float] | None = None,
) -> KitchenObject:
    path = "/apartment/" + tin.name
    x = tin.x + tin.direction * shift
    point = position or (x, 0.17, 0.777 + lift)
    contacts = [
        ContactForce(
            body_a="world", body_b=path, point=point, normal_on_b=(0, 0, 1), normal_force_n=support
        )
    ]
    if hand:
        contacts.append(
            ContactForce(
                body_a=path,
                body_b=f"main/{hand}_hand/finger_1",
                point=point,
                normal_on_b=(1, 0, 0),
                normal_force_n=finger_force,
            )
        )
        if pinch:
            contacts.append(
                ContactForce(
                    body_a=path,
                    body_b=f"main/{hand}_hand/finger_2",
                    point=point,
                    normal_on_b=(-1, 0, 0),
                    normal_force_n=4.5,
                )
            )
    other = LEFT if tin is RIGHT else RIGHT
    neighbors = [NearbyBody(name=other.name, position=(other.x, 0.17, 0.777), radius_m=0.074)]
    if clutter:
        neighbors.append(
            NearbyBody(name="mug", position=(x + 0.1 * tin.direction, 0.2, 0.77), radius_m=0.04)
        )
    return KitchenObject(
        main_pose=(0, 0, 0, 0, 0, 0, 1),
        frame_id="apartment",
        body_path=path,
        size=(0.067, 0.067, 0.112),
        neighbors=tuple(neighbors),
        snapshot=ContactSnapshot(
            ts=stamp,
            entity=tin.name,
            backend="mujoco",
            pose=(*point, *Rotation.from_euler("x", tilt, degrees=True).as_quat()),
            velocity=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
            contacts=tuple(contacts),
        ),
    )


def ready(*, clutter: bool = False) -> TinActions:
    area = TinActions()
    for i in range(26):
        t = i * 0.02
        for tin in (LEFT, RIGHT):
            area.observe(tin_sample(tin, 100 + t, clutter=clutter), t, 100 + t)
    return area


def _neutral() -> KeypointPoses:
    return KeypointPoses(np.zeros((6, 3)), np.tile([1.0, 0.0, 0.0, 0.0], (6, 1)))


def _start(area: TinActions) -> ProgramExecution:
    context = area.context(0.50, EDGE.root, QUAT, None)
    context.resolve(RIGHT_ACTION, context.revision)
    program = area.prepare(RIGHT_ACTION, _neutral(), _neutral(), 0.50, 0.25, 1.0)
    assert program is not None
    run = ProgramExecution(program, "map", 0.5, area.digest)
    area.start(RIGHT_ACTION, run)
    return run


def test_room_observations_are_visible_outside_reach_but_only_local_tins_can_be_bound() -> None:
    kitchen = KitchenActions(None, MODEL_DIR)
    for i in range(26):
        t = i * 0.02
        frame = KitchenFrame(objects=tuple(tin_sample(tin, t) for tin in (LEFT, RIGHT)))
        kitchen.observe_frame(frame, t, t, np.zeros(3))
    distant = kitchen.context(0.5, np.zeros(3), QUAT, None)
    assert {obj.target for obj in distant.objects} == {LEFT.name, RIGHT.name}
    assert all(obj.hint and not obj.collections for obj in distant.objects)
    assert not any(o.target in (LEFT.name, RIGHT.name) for o in distant.offers)
    frame = KitchenFrame(objects=tuple(tin_sample(tin, 0.52) for tin in (LEFT, RIGHT)))
    kitchen.observe_frame(frame, 0.52, 0.52, EDGE.root)
    nearby = kitchen.context(0.52, EDGE.root, QUAT, None)
    assert [obj.target for obj in nearby.objects] == [RIGHT.name, LEFT.name]
    assert all(obj.collections == ("tins_on_table", "tins_in_strip") for obj in nearby.objects)
    assert [obj.destinations["outward"] for obj in nearby.objects] == [
        f"{RIGHT.name}_out",
        f"{LEFT.name}_out",
    ]
    assert kitchen.context(0.8, EDGE.root, QUAT, None).objects == ()


def test_tin_selection_is_local_and_never_uses_a_stale_tote_revision() -> None:
    kitchen = KitchenActions(None, MODEL_DIR)
    original = kitchen.active.revision
    for i in range(26):
        for tin in (LEFT, RIGHT):
            t = i * 0.02
            kitchen.observe(tin_sample(tin, t), t, t, EDGE.root)
    assert kitchen.active is kitchen.tins
    area = kitchen.tins
    ctx = area.context(0.5, EDGE.root, QUAT, None)
    assert ctx.resolve(RIGHT_ACTION, ctx.revision).object_name == RIGHT.label
    with pytest.raises(ValueError, match="expired"):
        ctx.resolve(RIGHT_ACTION, original)
    run = _start(area)
    kitchen.observe(tin_sample(RIGHT, 0.52), 0.52, 0.52, np.zeros(3))
    assert kitchen.active is area
    run.cancel("taken over", 0.53)
    area.refresh()
    assert area.current and area.current.state == "cancelled"
    kitchen.observe(tin_sample(RIGHT, 0.54), 0.54, 0.54, np.zeros(3))
    assert kitchen.active is area
    recovery = area.context(0.54, EDGE.root, QUAT, None)
    assert recovery.resolve(Action(verb="recover", target="tins"), recovery.revision)
    assert not run.running


def test_tin_focus_returns_to_totes_when_leaving_and_never_revives_old_choices() -> None:
    kitchen = KitchenActions(None, MODEL_DIR)
    rev = kitchen.active.revision
    kitchen.observe(tin_sample(RIGHT, 1.0), 1.0, 1.0, EDGE.root)
    kitchen.observe(tin_sample(RIGHT, 1.02), 1.02, 1.02, np.zeros(3))
    assert kitchen.active is kitchen.totes and kitchen.active.revision != rev


@pytest.mark.parametrize("tin", [LEFT, RIGHT])
@pytest.mark.parametrize(
    ("pad_depth", "expected"), [(-0.028, 0.030), (0.014, 0), (0.024, -0.015), (0.04, -0.019)]
)
def test_pre_slide_depth_alignment_is_measured_once_and_bounded(
    tin: Tin, pad_depth: float, expected: float
) -> None:
    area = ready()
    obs = area.latest[tin.name].observation
    program = tin.slide(_neutral(), obs.object_position)
    wrists = KeypointPoses(np.zeros((2, 3)), np.tile([1.0, 0, 0, 0], (2, 1)))
    wrists.positions[tin.hand, 1] = obs.object_position[1] + pad_depth
    # Change the observation after contact to expose an accidental feedback loop.
    for index, stage in enumerate(program.stages):
        now = 0.5 + 6 * index
        original = stage.target.positions.copy()
        update = program.step(now, wrists, settled=True, observation=replace(obs, time=now))
        assert update is not None
        if stage.name == "slide" and expected:
            assert update.correction
            aligned = program.stages[index - 1].target.positions.copy()
            aligned[tin.hand, 1] += expected
            aligned[tin.hand, 2] += 0.75 * min(expected, 0)
            np.testing.assert_allclose(update.target.positions, aligned)
            now += 1.1
            wrists.positions[tin.hand, 1] = obs.object_position[1]
            update = program.step(now, wrists, settled=True, observation=replace(obs, time=now))
            assert update is not None
        assert not update.correction
        planned = original.copy()
        if stage.name in ("slide", "unload", "retract"):
            planned[tin.hand, 1] += expected
            if stage.name == "slide":
                planned[tin.hand, 2] += 0.28 * min(expected, 0)
            wrists.positions[tin.hand, 1] = 0.02
        np.testing.assert_array_equal(stage.target.positions, original)
        np.testing.assert_allclose(update.target.positions, planned, atol=1e-10)


@pytest.mark.parametrize("stale", [False, True])
def test_slide_stops_before_a_blind_correction(stale: bool) -> None:
    area = ready()
    obs = area.latest[RIGHT.name].observation
    program = RIGHT.slide(_neutral(), obs.object_position)
    wrists = KeypointPoses(np.zeros((2, 3)), np.tile([1.0, 0, 0, 0], (2, 1)))
    for i in range(3):
        program.step(0.5 + 6 * i, wrists, settled=True, observation=obs)
    with pytest.raises(ValueError, match="fresh tin" if stale else "corridor"):
        program.step(
            18.5, wrists, settled=True, observation=obs if stale else replace(obs, time=18.5)
        )


def test_never_correct_depth_in_contact() -> None:
    obs = ready().latest[RIGHT.name].observation
    program = RIGHT.slide(_neutral(), obs.object_position)
    wrists = KeypointPoses(np.zeros((2, 3)), np.tile([1.0, 0, 0, 0], (2, 1)))
    wrists.positions[1, 1] = obs.object_position[1] + 0.03
    for i in range(3):
        program.step(i * 6, wrists, settled=True, observation=obs)
    with pytest.raises(ValueError, match="after contact"):
        program.step(18, wrists, settled=True, observation=replace(obs, time=18, robot_force=1.0))


def test_partial_slide_requires_a_new_request_and_clear_geometry() -> None:
    area = ready()
    area.observe(tin_sample(RIGHT, 100.52, shift=0.040), 0.52, 100.52)
    area.observe(tin_sample(LEFT, 100.52, shift=0.080), 0.52, 100.52)
    ctx = area.context(0.52, EDGE.root, QUAT, None)
    assert ctx.resolve(RIGHT_ACTION, ctx.revision)
    assert area.execution is None
    area.observe(tin_sample(RIGHT, 100.54, shift=0.04, clutter=True), 0.54, 100.54)
    ctx = area.context(0.54, EDGE.root, QUAT, None)
    with pytest.raises(ValueError, match="blocked"):
        ctx.resolve(RIGHT_ACTION, ctx.revision)
    area.observe(tin_sample(RIGHT, 100.56, shift=-0.041), 0.56, 100.56)
    ctx = area.context(0.56, AWAY.root, QUAT, None)
    assert "outside the starting strip" in ctx.detail
    assert "Tins apart" not in ctx.detail
    # The slide is over. Moving a can out of that strip no longer hides
    # a possible change of stance for an independent pickup.
    assert {(o.verb, o.target) for o in ctx.offers if not o.reason} == {("approach", LEFT.name)}


def test_finished_tins_offer_an_exit_and_recheck_the_world_after_withdrawal() -> None:
    area = ready()
    approach = Action(verb="approach", target="tins")
    for tin in (RIGHT, LEFT):
        area.observe(tin_sample(tin, 100.52, shift=0.07), 0.52, 100.52)
    ctx = area.context(0.52, EDGE.root, QUAT, None)
    assert ctx.offers[0].verb == "step_back"
    assert ctx.resolve(Action(verb="step_back", target="tins"), ctx.revision)
    with pytest.raises(ValueError, match="Tins apart"):
        ctx.resolve(approach, ctx.revision)
    ctx = area.context(0.52, AWAY.root, QUAT, None)
    assert {(o.verb, o.target) for o in ctx.offers if not o.reason} == {
        ("approach", RIGHT.name),
        ("approach", LEFT.name),
    }
    assert "Walk to another side" in ctx.detail
    # The scene can change even after a routine is complete.
    area.observe(tin_sample(RIGHT, 100.54), 0.54, 100.54)
    ctx = area.context(0.54, AWAY.root, QUAT, None)
    assert ctx.resolve(approach, ctx.revision)
    assert "Tins apart" not in area.context(0.7, AWAY.root, QUAT, None).detail


def test_slide_rejects_bad_stance_expiry_unknown_clutter_and_changed_dimensions() -> None:
    area = ready()
    for root in (np.array([-1.30, 0.686, 0.77]), np.array([-1.30, 0.81, 0.77])):
        ctx = area.context(0.5, root, QUAT, None)
        approach = ctx.offers[0]
        assert approach.verb == "approach"
        assert approach.position == pytest.approx((-1.30, 0.714, 0.0))
        assert approach.footprint and approach.footprint[0] == pytest.approx((0.0, -0.21))
        with pytest.raises(ValueError, match="Line up"):
            ctx.resolve(RIGHT_ACTION, ctx.revision)
    with pytest.raises(ValueError, match="expired"):
        area.fresh(0.61)
    ctx = area.context(0.5, EDGE.root, np.array([1.0, 0, 0, 0]), None)
    assert ctx.offers[0].verb == "approach" and "Turn right 90°" in ctx.detail
    ctx = ready(clutter=True).context(0.5, EDGE.root, QUAT, None)
    with pytest.raises(ValueError, match="mug"):
        ctx.resolve(RIGHT_ACTION, ctx.revision)
    area.observe(tin_sample(RIGHT, 100.52).model_copy(update={"neighbors": None}), 0.52, 100.52)
    ctx = area.context(0.52, EDGE.root, QUAT, None)
    with pytest.raises(ValueError, match="movable objects"):
        ctx.resolve(RIGHT_ACTION, ctx.revision)
    area.observe(
        tin_sample(RIGHT, 100.54).model_copy(update={"size": (0.1, 0.1, 0.2)}), 0.54, 100.54
    )
    with pytest.raises(ValueError, match="dimensions"):
        area.fresh(0.54)


@pytest.mark.parametrize(
    ("message", "match"),
    [
        (tin_sample(RIGHT, 100.52, hand="left"), "selected fingers"),
        (tin_sample(RIGHT, 100.52, hand="right"), "outside the slide"),
        (tin_sample(LEFT, 100.52, hand="left"), "Unexpected contact"),
        (tin_sample(LEFT, 100.52, shift=0.006), "Unexpected contact"),
        (tin_sample(RIGHT, 100.52, tilt=9.0), "tipped"),
        (tin_sample(RIGHT, 100.52, shift=0.015), "before finger contact"),
        (tin_sample(RIGHT, 100.62), "gap"),
    ],
)
def test_one_bad_sample_blocks_progress_even_if_the_next_one_looks_good(
    message: KitchenObject, match: str
) -> None:
    area = ready()
    _start(area)
    t = message.snapshot.ts
    area.observe(message, t - 100, t)
    area.observe(tin_sample(RIGHT, t + 0.02), t - 100 + 0.02, t + 0.02)
    with pytest.raises(ValueError, match=match):
        area.fresh(t - 100 + 0.02)


@pytest.mark.parametrize(
    ("hand", "shift", "support", "succeeds"),
    [
        ("right", 0.086, 1.86, True),
        ("right", 0.01, 1.86, False),
        ("", 0.0, 1.86, False),
        ("right", 0.09, 0.0, False),
    ],
)
def test_program_completion_needs_a_measured_push_and_sustained_support(
    hand: str, shift: float, support: float, succeeds: bool
) -> None:
    area = ready()
    run = _start(area)
    run.program.index = 3  # slide
    for i in range(1, 32):
        t = 0.5 + 0.02 * i
        area.observe(
            tin_sample(
                RIGHT,
                100 + t,
                hand=hand if i < 4 else "",
                shift=shift if i >= 3 else 0.0,
                support=support,
            ),
            t,
            100 + t,
        )
        area.observe(tin_sample(LEFT, 100 + t), t, 100 + t)
        area.fresh(t)
    pose = _neutral()
    pose.positions[0] = EDGE.root
    pose.orientations[0] = QUAT
    pose.positions[4:6] = run.program.stages[-1].target.positions[:2]
    run.state = "completed"
    area.refresh(pose)
    assert area.current is not None
    assert area.current.state == ("succeeded" if succeeds else "failed")
    if succeeds:
        ctx = area.context(1.13, EDGE.root, QUAT, None)
        assert ctx.resolve(Action(verb="slide", target=LEFT.name), ctx.revision)
        with pytest.raises(ValueError, match="starting strip"):
            ctx.resolve(RIGHT_ACTION, ctx.revision)


def test_one_snapshot_per_solve_preserves_both_tins_and_source_time() -> None:
    a, b = tin_sample(LEFT, 1.24), tin_sample(RIGHT, 1.24)
    frame = KitchenFrame(objects=(a, b))
    assert frame.ts == 1.24 and KitchenFrame.model_validate_json(frame.model_dump_json()) == frame
    with pytest.raises(ValueError, match="Duplicate"):
        KitchenFrame(objects=(a, a))
    for other in (tin_sample(RIGHT, 1.22), b.model_copy(update={"frame_id": "another"})):
        with pytest.raises(ValueError, match="one solve"):
            KitchenFrame(objects=(a, other))


@pytest.mark.parametrize(
    "first_depth,after_trim,final_depth,expected",
    [
        (0.7508, 0.7508, 0.7508, "succeeded"),
        (0.6982, 0.721, 0.721, "succeeded"),
        (0.7583, 0.733, 0.733, "succeeded"),
        (0.7583, 0.7541, 0.735, "succeeded"),
        (0.7583, 0.7541, 0.7541, "failed"),
    ],
)
def test_wait_out_the_final_step_before_testing_tin_reach(
    first_depth: float, after_trim: float, final_depth: float, expected: str
) -> None:
    # Desktop trace 3c6f reached 0.7551 m before settling near 0.751 m.
    area = ready()
    request = Action(verb="approach", target="tins")
    start = _neutral()
    start.positions[:] = AWAY.root
    start.orientations[:] = QUAT
    program = area.prepare(request, start, _neutral(), 0.50, 0.25, 1.0)
    assert program is not None
    run = ProgramExecution(program, "map", 0.50, area.digest)
    area.start(request, run)
    assert len(program.stages) == 1
    assert run.advance(0.50, start)
    end = program.reference_end
    here = _neutral()
    here.positions[4:6] = program.stages[-1].target.positions[:2]
    here.positions[2:4] = [[-1.433, 0.72, 0.035], [-1.167, 0.72, 0.035]]
    here.positions[0] = EDGE.root
    here.orientations[0] = QUAT
    t = 0.50
    # The first and repeated approaches in a896 stopped at 0.758 m. A
    # second identical open-loop target did not move the robot any closer.
    trims = 0
    while run.running and t < end + 4:
        t += 0.02
        # In 6344 the first check after correction was 1.1 mm short.
        # The same reference moved inside the band within another 0.2 s.
        if trims:
            here.positions[0, 1] = after_trim if t < program.reference_end + 1.05 else final_depth
        else:
            here.positions[0, 1] = 0.7551 if t < end + 0.55 else first_depth
        for tin in (LEFT, RIGHT):
            area.observe(tin_sample(tin, 100 + t), t, 100 + t)
        area.fresh(t)
        update = run.advance(t, here)
        if update:
            assert update.correction and t >= end + program.settle_seconds
            assert program.openings == (1, 1) and program.phase == "align"
            delta = update.target.positions - program.stages[-1].target.positions
            assert 0 < abs(delta[0, 1]) <= 0.02601
            assert abs(first_depth + delta[0, 1] - 0.7255) < abs(first_depth - 0.7255)
            np.testing.assert_allclose(delta, np.tile([0, delta[0, 1], 0], (3, 1)), atol=1e-10)
            here.positions[4:6] = update.target.positions[:2]
            trims += 1
        area.refresh(here)
        if t < end + 0.55:
            assert run.running
    assert trims == int(first_depth > 0.751 or first_depth < 0.700)
    if trims and after_trim > 0.753:
        assert program.reference_end + 1.05 <= t < end + 4
    assert area.current is not None
    assert area.current.state == expected
    if expected == "failed":
        assert "1.1 mm too far" in area.current.detail
        menu = area.context(t, here.positions[0], QUAT, None)
        assert menu.state == "ready"
        assert menu.resolve(request, menu.revision)
        with pytest.raises(ValueError, match="too far"):
            menu.resolve(Action(verb="pick", target=RIGHT.name), menu.revision)


def _lift(area: TinActions, tin: Tin) -> tuple[ProgramExecution, TinTransfer]:
    action = Action(verb="pick", target=tin.name)
    context = area.context(0.5, EDGE.root, QUAT, None)
    offer = context.resolve(action, context.revision)
    assert offer.produces == tin.held
    program = area.prepare(action, _neutral(), _neutral(), 0.5, 0.25, 1)
    assert isinstance(program, TinTransfer)
    run = ProgramExecution(program, "map", 0.5, area.digest)
    area.start(action, run)
    return run, program


def _phase(program: TinTransfer, name: str) -> None:
    program.index = next(i for i, stage in enumerate(program.stages) if stage.name == name)
    program.reference_end = 0


def _hold(area: TinActions, tin: Tin) -> tuple[ProgramExecution, TinTransfer]:
    run, program = _lift(area, tin)
    _phase(program, "lift")
    for item in (RIGHT, LEFT):
        observed = (
            tin_sample(
                item,
                100.52,
                lift=0.052,
                hand="right" if tin.hand else "left",
                support=0,
                pinch=True,
            )
            if item is tin
            else tin_sample(item, 100.52)
        )
        area.observe(observed, 0.52, 100.52)
    run.observation = area.fresh(0.52).observation
    assert run.advance(0.52, _neutral()) is None
    area.refresh()
    assert area.current and area.current.state == "succeeded"
    assert program.waiting and run.running and area.state == tin.held
    return run, program


@pytest.mark.parametrize(("tin", "pitch"), [(RIGHT, 0.0), (LEFT, 3.0)])
def test_carried_tin_leaves_pickup_lean_once_without_changing_grasp(tin: Tin, pitch: float) -> None:
    area = ready()
    _, program = _hold(area, tin)
    program.carried = True
    pose = _neutral()
    pose.orientations[1] = Rotation.from_euler("y", 10, degrees=True).as_quat(scalar_first=True)
    reference = GlobalReference(pose, EDGE.root, QUAT)
    opening = program.opening
    last = 10.0
    for _ in range(90):
        program.drive(reference, area.fresh(0.52), np.array([-0.2, 0, 0]), 0.02)
        rotation = Rotation.from_quat(reference.local_orientations[1], scalar_first=True)
        measured = rotation.as_euler("xyz", degrees=True)[1]
        assert -1e-8 <= last - measured < 0.2
        assert 0.65 < program.opening <= opening
        assert program.openings[1 - tin.hand] == 1
        last = measured
    assert last == pytest.approx(pitch, abs=1e-6)
    assert reference.local_positions[4 + tin.hand, 2] == pytest.approx(0.13)


def test_stop_over_table_trims_excess_height_without_releasing() -> None:
    area = ready()
    _, program = _hold(area, LEFT)
    program.carried = True
    reference = GlobalReference(_neutral(), EDGE.root, QUAT)
    sample = area.fresh(0.52)
    for _ in range(60):
        program.drive(reference, sample, np.array([0.0, 0.2, 0.0]), 0.02)
    high = replace(sample, observation=replace(sample.observation, clearance=0.224))
    wrist = reference.local_positions[4, 2]
    stopped = program.drive(reference, high, np.zeros(3), 0.02)
    np.testing.assert_array_equal(stopped, np.zeros(3))
    assert 0 < wrist - reference.local_positions[4, 2] <= 0.00081
    assert program.waiting and program.opening < 0.67
    aisle = replace(high, observation=replace(high.observation, object_position=(-1.3, 0.6, 1.0)))
    program.drive(reference, aisle, np.zeros(3), 0.02)
    assert reference.local_positions[4, 2] == pytest.approx(wrist)


@pytest.mark.parametrize(("tin", "lean"), [(RIGHT, 0.546), (LEFT, 0.611)])
@pytest.mark.parametrize("spot", ["home", "out"])
def test_resume_single_hand_after_measured_lean(tin: Tin, lean: float, spot: str) -> None:
    area = ready()
    run, program = _hold(area, tin)
    assert program.openings[1 - tin.hand] == 1
    assert 0.65 < program.openings[tin.hand] < 0.68
    root = np.array([-1.31, lean, 0.77])
    menu = area.context(0.52, root, QUAT, None)
    assert {(o.verb, o.target) for o in menu.offers if not o.reason} == {
        ("place", f"{tin.name}_out"),
        ("place", f"{tin.name}_home"),
    }
    assert all(
        o.reason for o in area.context(0.52, np.array([-1.31, 0.25, 0.77]), QUAT, None).offers
    )
    with pytest.raises(ValueError, match="different tin"):
        program.choose("wrong_home")
    action = Action(verb="place", target=f"{tin.name}_{spot}")
    chosen = menu.resolve(action, menu.revision)
    assert area.prepare(action, _neutral(), _neutral(), 0.52, 0.25, 1) is None
    area.start(action, run)
    assert run.advance(0.54, _neutral()) and program.phase == "move"
    assert area.execution is run and area.selected is tin
    assert not program.waiting and program.openings[1 - tin.hand] == 1
    moving = area.context(0.54, root, QUAT, None)
    offer = next(o for o in moving.offers if o.target == action.target)
    assert offer.reason and offer.position == chosen.position
    assert offer.position is not None and program.destination is not None
    np.testing.assert_allclose(offer.position, program.destination)


@pytest.mark.parametrize("event", ["stop", "slip", "obstruction", "expired", "missing"])
def test_a_successful_pick_can_still_lose_its_hold(event: str) -> None:
    area = ready()
    run, program = _hold(area, RIGHT)
    if event == "stop":
        run.cancel("Stopped while choosing", 0.54)
    elif event == "obstruction":
        area.observe(
            tin_sample(
                RIGHT, 100.54, hand="right", pinch=True, support=0, lift=0.052, clutter=True
            ),
            0.54,
            100.54,
        )
        with pytest.raises(ValueError, match="mug"):
            area.fresh(0.54)
        return
    else:
        if event == "slip":
            run.observation = ObjectObservation(0.54, (-1.39, 0.17, 0.827), (0, 0), 0, 0.05)
        elif event == "missing":
            run.observation = None
        run.advance(0.64 if event == "expired" else 0.54, _neutral())
    area.refresh()
    assert area.state == "interrupted" and not run.running
    assert area.current and area.current.state == "succeeded"
    assert area.possession and area.possession.pickup == area.current
    assert area.possession.state == "unconfirmed" and area.possession.detail == run.reason
    assert program.openings[1] < 1
    assert all(o.reason for o in area.context(0.54, EDGE.root, QUAT, None).offers)


@pytest.mark.parametrize("one_finger", [True, False])
def test_one_finger_or_table_contact_is_not_a_lift(one_finger: bool) -> None:
    area = ready()
    run, program = _lift(area, LEFT)
    _phase(program, "lift")
    run.observation = ObjectObservation(
        0.52, (-1.21, 0.17, 0.777), (0 if one_finger else 4.2, 0), 1.86, 0
    )
    run.advance(0.52, _neutral())
    area.refresh()
    assert area.state == "interrupted" and run.reason
    assert ("Opposing" if one_finger else "lift") in run.reason


@pytest.mark.parametrize("failure", ["hover", "gap", "bump", "miss", "ok"])
def test_tin_requires_continuous_support_before_opening(failure: str) -> None:
    area = ready()
    _, program = _hold(area, RIGHT)
    program.choose("tin_1_out")
    _phase(program, "place")
    neutral = _neutral()
    wrists = KeypointPoses(neutral.positions[4:6], neutral.orientations[4:6])
    program.reference_end = 0.34
    assert program.destination is not None
    origin = program.destination.copy()
    if failure == "miss":
        origin[1] += 0.04
    for tick in range(12):
        if failure == "gap" and tick in (6, 7, 8):
            continue
        t = 0.54 + tick * 0.02
        supported = failure != "hover" and not (failure == "bump" and tick == 9)
        reading = ObjectObservation(
            t,
            tuple(origin),
            (0, 10),
            1 if supported else 0,
            0.0006 if supported else 0.004,
            robot_force=20,
        )
        if failure == "miss" and tick == 11:
            with pytest.raises(ValueError, match="missed"):
                program.step(t, wrists, settled=True, observation=reading)
            return
        update = program.step(t, wrists, settled=True, observation=reading)
    if failure == "ok":
        assert program.phase == "release" and program.openings == (1, 0.668)
        now = t + 0.5
        program.step(now, wrists, settled=True, observation=replace(reading, time=now))
        assert 0.668 < program.openings[1] < 0.8
        now = t + 1.4
        program.step(now, wrists, settled=True, observation=replace(reading, time=now))
        assert program.openings == (1, 1)
    else:
        assert program.phase == "place" and program.openings[1] < 1
        if failure == "hover":
            assert update and update.correction


@pytest.mark.parametrize("event", ["supported", "suspended", "gap", "wrong_hand"])
def test_interrupted_pinches_must_be_supported_before_reset(event: str) -> None:
    area = ready()
    run, _ = _hold(area, RIGHT)
    run.cancel("Stopped while choosing", 0.53)
    area.refresh()
    for i in range(26):
        if event == "gap" and i in (18, 19, 20):
            continue
        t = 0.54 + i * 0.02
        hand = "left" if event == "wrong_hand" else "right"
        area.observe(
            tin_sample(
                RIGHT,
                100 + t,
                hand=hand,
                pinch=True,
                support=0 if event == "suspended" else 1.8,
                lift=0.05 if event == "suspended" else 0,
            ),
            t,
            100 + t,
        )
        area.observe(tin_sample(LEFT, 100 + t), t, 100 + t)
    menu = area.context(1.04, EDGE.root, QUAT, None)
    recovery = Action(verb="recover", target="tins")
    if event != "supported":
        assert all(o.reason for o in menu.offers)
        reason = "outside the selected fingers" if event == "wrong_hand" else "support"
        with pytest.raises(ValueError, match=reason):
            menu.resolve(recovery, menu.revision)
        return
    assert menu.resolve(recovery, menu.revision).label == "Release and reset"
    start = _neutral()
    start.positions[:] = EDGE.root
    start.orientations[:] = QUAT
    recovery_program = area.prepare(recovery, start, _neutral(), 1.04, 0.25, 1)
    assert recovery_program is not None
    stage = recovery_program.stages[0]
    assert stage.name == "release" and stage.opening == 1
    np.testing.assert_array_equal(stage.target.positions, start.positions[[4, 5, 1]])
    reset = ProgramExecution(recovery_program, "map", 1.04, area.digest)
    area.start(recovery, reset)
    area.observe(tin_sample(RIGHT, 101.06, hand="right", pinch=True, support=0), 1.06, 101.06)
    with pytest.raises(ValueError, match="Support changed"):
        area.fresh(1.06)


def test_open_single_pad_can_be_centred_once_only() -> None:
    area = ready()
    _, program = _hold(area, LEFT)
    program.choose("tin_2_out")
    _phase(program, "release")
    assert program.destination is not None
    observation = ObjectObservation(
        1, tuple(program.destination), (0, 0), 1.8, 0.0006, robot_force=1.5
    )
    neutral = _neutral()
    wrists = KeypointPoses(neutral.positions[4:6], neutral.orientations[4:6])
    wrists.positions[LEFT.hand] = program.destination - np.array([0.158, 0.012, -0.020])
    correction = program.step(1, wrists, settled=True, observation=observation)
    assert correction and correction.correction
    assert program.openings == (1, 1)
    assert program.phase == "release"
    observation = ObjectObservation(
        2.4, tuple(program.destination), (0, 0), 1.8, 0.0006, robot_force=1.5
    )
    with pytest.raises(ValueError, match="touching"):
        program.step(2.4, wrists, settled=True, observation=observation)


@pytest.mark.parametrize("event", ["light", "pinched", "heavy", "drift", "unsupported", "late"])
def test_clear_open_finger_from_rim_before_withdrawing(event: str) -> None:
    area = ready()
    run, _ = _hold(area, LEFT)
    run.cancel("Stopped at the rim", 0.53)
    area.refresh()
    for i in range(26):
        t = 0.54 + i * 0.02
        area.observe(
            tin_sample(LEFT, 100 + t, hand="left", finger_force=1.1, support=2.7), t, 100 + t
        )
        area.observe(tin_sample(RIGHT, 100 + t), t, 100 + t)
    action = Action(verb="recover", target="tins")
    start = _neutral()
    start.positions[:] = EDGE.root
    start.orientations[:] = QUAT
    start.positions[4] = [-1.21, 0.26, 0.94]
    program = area.prepare(action, start, _neutral(), 1.04, 0.25, 1)
    assert program is not None
    release, unload, withdraw = program.stages[:3]
    assert (release.name, unload.name, withdraw.name) == ("release", "unload", "withdraw")
    offset = np.zeros((3, 3))
    offset[0, 2] = 0.032
    np.testing.assert_allclose(unload.target.positions, release.target.positions + offset)
    assert unload.opening == release.opening == 1
    area.start(action, ProgramExecution(program, "map", 1.04, area.digest))
    program.index = 2 if event == "late" else 1
    sample = tin_sample(
        LEFT,
        101.06,
        hand="left",
        finger_force=4.2 if event == "heavy" else 1.2,
        pinch=event == "pinched",
        shift=0.005 if event == "drift" else 0,
        support=0.4 if event == "unsupported" else 2.5,
    )
    area.observe(sample, 1.06, 101.06)
    if event == "light":
        area.fresh(1.06)
    else:
        with pytest.raises(ValueError, match="still touching" if event == "late" else "open hand"):
            area.fresh(1.06)


@pytest.mark.parametrize("event", ["centred", "side", "deep", "low"])
def test_finish_the_step_above_the_rim_or_stop(event: str) -> None:
    area = ready()
    _, program = _lift(area, LEFT)
    neutral = _neutral()
    wrists = KeypointPoses(neutral.positions[4:6].copy(), neutral.orientations[4:6].copy())
    reading = area.latest[LEFT.name].observation
    _phase(program, "raise")
    reach = program.step(0.5, wrists, settled=True, observation=reading)
    assert reach and program.phase == "reach" and isinstance(reach.walk, PickupSteps)
    # Captured clear approach and the offset just before a rim strike.
    error = {
        "centred": (0.008, 0.009, 0.122),
        "side": (0.043, -0.023, 0.120),
        "deep": (0.004, -0.047, 0.115),
        "low": (0.004, -0.002, 0.094),
    }[event]
    wrists.orientations[0] = [1, 0, 0, 0]
    wrists.positions[0] = np.asarray(reading.object_position) + error - np.array([0.158, 0, 0])
    now = program.reference_end + 0.44
    reading = replace(reading, time=now)
    if event != "centred":
        with pytest.raises(ValueError, match="entry band"):
            program.step(now, wrists, settled=True, observation=reading)
        assert program.phase == "reach" and program.openings == (1, 1)
        return
    lower = program.step(now, wrists, settled=True, observation=reading)
    assert lower and isinstance(lower.walk, PlantedFeet)
    np.testing.assert_allclose(lower.walk.targets, reach.walk.stance(reach.target).targets)


@pytest.mark.parametrize("tin", [LEFT, RIGHT])
def test_landing_with_light_support_preserves_the_pinch_and_feet(tin: Tin) -> None:
    area = ready()
    _, program = _hold(area, tin)
    program.choose(f"{tin.name}_out")
    _phase(program, "place")
    assert program.destination is not None
    reading = ObjectObservation(
        1,
        tuple(program.destination),
        (0, 14) if tin.hand else (14, 0),
        0.25,
        0.0006,
        robot_force=28,
    )
    neutral = _neutral()
    wrists = KeypointPoses(neutral.positions[4:6], neutral.orientations[4:6])
    start = program.stages[program.index].target.positions.copy()
    update = program.step(1, wrists, settled=True, observation=reading)
    assert update and update.correction and isinstance(update.walk, PlantedFeet)
    height = 0.005 if tin.hand else 0
    assert update.target.positions[tin.hand, 2] == pytest.approx(
        start[tin.hand, 2] + height - 0.003
    )
    assert program.phase == "place" and program.openings[tin.hand] < 1
    # Support must persist after the adjustment.
    for i in range(60):
        t = 1.02 + i * 0.02
        program.step(
            t, wrists, settled=True, observation=replace(reading, time=t, support_force=1.3)
        )
    assert program.phase == "release" and 0.668 < program.openings[tin.hand] < 1


@pytest.mark.parametrize(
    "event", ["centred", "still_short", "contact", "unsupported", "missing", "far"]
)
def test_open_entry_measures_depth_before_closing(event: str) -> None:
    area = ready()
    _, program = _lift(area, LEFT)
    reading = area.latest[LEFT.name].observation
    _phase(program, "lower")
    neutral = _neutral()
    wrists = KeypointPoses(neutral.positions[4:6].copy(), neutral.orientations[4:6].copy())
    # A shallow but laterally valid grasp from the second pickup after walking.
    rotation = Rotation.from_euler("ZY", [-90, 54], degrees=True)
    wrists.orientations[0] = rotation.as_quat(scalar_first=True)
    short = 0.031 if event == "far" else 0.021
    height = 0.021 if event == "far" else 0.027
    wrists.positions[0] = (
        np.asarray(reading.object_position)
        + np.array([0.008, short, height])
        - rotation.apply([0.158, 0, 0])
    )
    reading = replace(
        reading,
        robot_force=None if event == "missing" else 0.2 if event == "contact" else 0.0,
        support_force=0.1 if event == "unsupported" else reading.support_force,
    )
    if event not in ("centred", "still_short"):
        with pytest.raises(ValueError, match="Cannot centre"):
            program.step(0.50, wrists, settled=True, observation=reading)
        assert program.openings == (1, 1)
        return
    original = program.stages[program.index].target
    trim = program.step(0.5, wrists, settled=True, observation=reading)
    assert trim and trim.correction and isinstance(trim.walk, PlantedFeet)
    assert program.phase == "lower" and program.openings == (1, 1)
    delta = np.zeros_like(original.positions)
    delta[0] = [-0.008, -0.021, 0.005]
    np.testing.assert_allclose(trim.target.positions, original.positions + delta)
    np.testing.assert_array_equal(trim.target.orientations, original.orientations)
    now = program.reference_end + 0.44
    reading = replace(reading, time=now)
    if event == "still_short":
        with pytest.raises(ValueError, match="Cannot centre"):
            program.step(now, wrists, settled=True, observation=reading)
        assert program.openings == (1, 1)
        return
    wrists.positions[0] += delta[0]
    close = program.step(now, wrists, settled=True, observation=reading)
    assert close and close.walk is trim.walk
    np.testing.assert_allclose(close.target.positions, trim.target.positions)
    assert program.phase == "close" and program.openings[0] == pytest.approx(1.0)
    for elapsed in (0.25, 0.7, 1.2, 1.65):
        before = program.openings[0]
        program.step(
            now + elapsed, wrists, settled=True, observation=replace(reading, time=now + elapsed)
        )
        assert 0.668 <= program.openings[0] < before
    assert program.openings == (0.668, 1)


@pytest.mark.parametrize("tin", [LEFT, RIGHT])
@pytest.mark.parametrize("event", ["steady", "decaying", "dip", "gap"])
def test_preload_requires_margin_and_fresh_continuous_contact(tin: Tin, event: str) -> None:
    area = ready()
    _, program = _lift(area, tin)
    _phase(program, "close")
    program.reference_end = 0.32
    reading = area.latest[tin.name].observation
    neutral = _neutral()
    wrists = KeypointPoses(neutral.positions[4:6], neutral.orientations[4:6])
    for i in range(13):
        if event == "gap" and i in (7, 8):
            continue
        now = 0.501 + i * 0.02
        force = 4.9 - i * 0.15 if event == "decaying" else 4.9 if event == "dip" and i == 9 else 16
        forces = (force, 0.0) if tin is LEFT else (0.0, force)
        reading = replace(reading, time=now, finger_forces=forces)
        if i == 12 and event == "decaying":
            with pytest.raises(ValueError, match="6 N"):
                program.step(now, wrists, settled=True, observation=reading)
            assert program.phase == "close"
            return
        program.step(now, wrists, settled=True, observation=reading)
    if event in ("dip", "gap"):
        assert program.phase == "close"
        for i in range(13, 20):
            now = 0.501 + i * 0.02
            program.step(now, wrists, settled=True, observation=replace(reading, time=now))
    assert program.phase == "lift"


def test_late_gaps_cannot_extend_the_grasp_indefinitely() -> None:
    area = ready()
    _, program = _lift(area, RIGHT)
    _phase(program, "close")
    reading = replace(area.latest[RIGHT.name].observation, finger_forces=(0.0, 16.3))
    neutral = _neutral()
    wrists = KeypointPoses(neutral.positions[4:6], neutral.orientations[4:6])
    # One fresh, strong measurement every other 21 ms capture.
    for i in range(15):
        now = 0.43 + i * 0.042
        assert (
            program.step(now, wrists, settled=True, observation=replace(reading, time=now)) is None
        )
        assert program.phase == "close"
    with pytest.raises(ValueError, match="150 ms"):
        program.step(1.06, wrists, settled=True, observation=replace(reading, time=1.06))
    assert program.phase == "close"


def test_recovery_explains_tilt_that_blocks_withdrawal() -> None:
    area = ready()
    run, _ = _hold(area, LEFT)
    run.cancel("Grip lost", 0.53)
    area.refresh()
    for i in range(26):
        t = 0.54 + i * 0.02
        area.observe(tin_sample(LEFT, 100 + t, tilt=11.8), t, 100 + t)
        area.observe(tin_sample(RIGHT, 100 + t), t, 100 + t)
    menu = area.context(1.04, EDGE.root, QUAT, None)
    with pytest.raises(ValueError, match="Tin 2 tilted past 4°.*Reset the simulation"):
        menu.resolve(Action(verb="recover", target="tins"), menu.revision)


def _dropped(
    stamp: float,
    *,
    near: bool = False,
    hand: str = "",
    support: float = 1.86,
    tin: Tin = RIGHT,
    position: tuple[float, float, float] | None = None,
) -> KitchenObject:
    # a74d measured a cylinder resting on its side far from the table.
    sample = tin_sample(tin, stamp, tilt=90, hand=hand, support=support)
    if position is None:
        position = (-1.30, 0.81, 0.0341) if near else (-2.98, 2.79, 0.0341)
    snapshot = sample.snapshot.model_copy(
        update={
            "pose": (*position, *sample.snapshot.pose[3:]),
            "contacts": tuple(
                c.model_copy(update={"point": position}) for c in sample.snapshot.contacts
            ),
        }
    )
    return sample.model_copy(update={"snapshot": snapshot})


@pytest.mark.parametrize(
    ("position", "speed", "available"),
    [
        ((-0.46, 2.36, 0.9466), 0.003, True),  # counter
        ((-0.16, 2.36, 0.9466), 0.003, True),  # outside the landing patch
        ((-0.41, 2.41, 0.0341), 0.014, True),  # b75b after rolling off the end
        ((-0.41, 2.41, 0.0341), 0.030, False),
        ((-0.46, 2.36, 0.9666), 0.003, False),  # unsupported height
        ((-2.252, 2.4007, 0.8941), 0.0, True),  # 8503, settled below the counter lip
        ((-2.252, 2.4007, 0.8941), 0.03, False),
        ((-1.39, 0.17, 0.7541), 0.0, True),  # on its side at the original spot
    ],
)
def test_detached_tin_cannot_be_selected_as_an_upright_target(
    position: tuple[float, float, float], speed: float, available: bool
) -> None:
    area = ready()
    run, _ = _hold(area, RIGHT)
    run.cancel("Grip lost", 0.53)
    area.refresh()
    for i in range(26):
        t = 0.54 + i * 0.02
        dropped = _dropped(100 + t, position=position)
        velocity = (speed, 0.0, 0.0, 0.0, speed / 0.0335, 0.0)
        sample = dropped.snapshot.model_copy(update={"velocity": velocity})
        area.observe(dropped.model_copy(update={"snapshot": sample}), t, t + 100)
        area.observe(tin_sample(LEFT, 100 + t), t, t + 100)
    ctx = area.context(1.04, EDGE.root, QUAT, None)
    assert (ctx.state == "ready") == available
    assert not area.upright_on_table(RIGHT, 1.04)
    choices = [o for o in ctx.offers if o.target == RIGHT.name and not o.reason]
    if position[1] == 0.17:
        assert len(choices) == 1 and choices[0].verb == "pick"
        assert choices[0].method and "sideways" in choices[0].method
    else:
        assert not choices
    left = next(o for o in ctx.offers if o.verb == "pick" and o.target == LEFT.name)
    assert (left.reason is None) == available


@pytest.mark.parametrize("event", ["contact", "unsupported", "gap", "spin"])
def test_counter_drop_requires_continuous_separation(event: str) -> None:
    area = ready()
    run, _ = _hold(area, RIGHT)
    run.cancel("Grip lost", 0.53)
    area.refresh()
    for i in range(26):
        t = 0.54 + i * 0.02
        if event == "gap" and i in (18, 19, 20):
            continue
        sample = _dropped(
            100 + t,
            position=(-0.46, 2.36, 0.9466),
            hand="right" if i == 19 and event == "contact" else "",
            support=0.0 if i == 19 and event == "unsupported" else 1.86,
        )
        if event == "spin" and i == 19:
            snapshot = sample.snapshot.model_copy(update={"velocity": (0, 0, 0, 0, 5, 0)})
            sample = sample.model_copy(update={"snapshot": snapshot})
        area.observe(sample, t, t + 100)
        area.observe(tin_sample(LEFT, 100 + t), t, t + 100)
    ctx = area.context(1.04, EDGE.root, QUAT, None)
    assert ctx.state == "interrupted" and all(o.reason for o in ctx.offers)
    assert "settle clear of the hand on the counter" in ctx.detail


@pytest.mark.parametrize("fallen,other", [(RIGHT, LEFT), (LEFT, RIGHT)])
def test_counter_drop_releases_only_the_failed_grasp(fallen: Tin, other: Tin) -> None:
    kitchen = KitchenActions(None, MODEL_DIR)
    area = kitchen.tins
    for i in range(26):
        t = i * 0.02
        for item in (RIGHT, LEFT):
            kitchen.observe(tin_sample(item, 100 + t), t, 100 + t, EDGE.root)
    run, _ = _hold(area, fallen)
    assert kitchen.begin_walk()
    area.observe(tin_sample(fallen, 100.54, tilt=16), 0.54, 100.54)
    with pytest.raises(ValueError, match="tipped past 15°"):
        area.fresh(0.54)
    run.cancel(f"{fallen.label} tipped past 15°", 0.54)
    area.refresh()
    failed = area.current
    assert failed and failed.state == "succeeded"
    interruption = area.possession
    assert interruption and interruption.state == "unconfirmed"
    revision = area.revision

    # b75b: the detached tin rolls about 3 mm/s along the counter.
    def observe(t: float, root: FloatArray) -> None:
        dropped = _dropped(100 + t, tin=fallen, position=(-0.46 + t * 0.003, 2.36, 0.9466))
        kitchen.observe_frame(
            KitchenFrame(objects=(dropped, tin_sample(other, 100 + t))), t, 100 + t, root
        )

    for i in range(26):
        observe(0.56 + i * 0.02, np.array([-1.0, 1.94, 0.77]))
    assert kitchen.unloaded and not run.running and kitchen.active is kitchen.tins
    assert area.possession and area.possession.state == "lost"
    # Re-entering too close to the edge needs guidance, not a reset.
    close = np.array([-1.10, 0.534, 0.78])
    observe(1.07, close)
    near = kitchen.context(1.07, close, QUAT, None)
    assert "Back up about 18 cm" in near.detail
    assert all(o.reason for o in near.offers)
    observe(1.08, EDGE.root)
    menu = kitchen.context(1.08, EDGE.root, QUAT, None)
    assert menu.current == failed and menu.current.state == "succeeded"
    assert menu.possession and "tipped past 15°" in menu.possession.detail
    assert menu.possession.observed_at == pytest.approx(0.54)
    assert menu.possession.tilt_deg == pytest.approx(16)
    assert [o.target for o in menu.objects if o.collections] == [other.name]
    assert not any(o.verb == "recover" for o in menu.offers)
    with pytest.raises(ValueError, match="counter"):
        menu.resolve(Action(verb="pick", target=fallen.name), menu.revision)
    pick = Action(verb="pick", target=other.name)
    with pytest.raises(ValueError, match="expired"):
        menu.resolve(pick, revision)
    assert menu.resolve(pick, menu.revision).produces == other.held
    program = area.prepare(pick, _neutral(), _neutral(), 1.08, 0.25, 1)
    assert isinstance(program, TinTransfer)
    kitchen.start(pick, ProgramExecution(program, "map", 1.08, area.digest))
    for i in range(1, 81):
        t = 1.08 + i * 0.02
        observe(t, EDGE.root)
        assert area.fresh(t).observation.object_position[0] == other.x
    area.observe(_dropped(102.70, tin=fallen, near=True), 2.70, 102.70)
    with pytest.raises(ValueError, match="no longer clear"):
        area.fresh(2.70)


@pytest.mark.parametrize("event", ["floor", "contact", "unsupported", "gap", "footpath"])
def test_dropped_tin_requires_observed_separation_before_other_work(event: str) -> None:
    kitchen = KitchenActions(None, MODEL_DIR)
    area = kitchen.tins
    for i in range(26):
        t = i * 0.02
        for item in (RIGHT, LEFT):
            kitchen.observe(tin_sample(item, 100 + t), t, 100 + t, EDGE.root)
    run, _ = _hold(area, RIGHT)
    run.cancel("Manual takeover", 0.53)
    area.refresh()
    interrupted = area.revision
    for i in range(26):
        if event == "gap" and i in (18, 19, 20):
            continue
        t = 0.54 + i * 0.02
        dropped = _dropped(
            100 + t,
            near=event == "footpath",
            hand="right" if event == "contact" else "",
            support=0.0 if event == "unsupported" else 1.86,
        )
        kitchen.observe_frame(
            KitchenFrame(objects=(dropped, tin_sample(LEFT, 100 + t))), t, 100 + t, EDGE.root
        )
        if i == 21:
            assert not kitchen.unloaded
    ctx = kitchen.context(1.04, EDGE.root, QUAT, None)
    assert ctx.current and ctx.current.state == "succeeded" and not run.running
    assert ctx.possession and ctx.possession.pickup == ctx.current
    if event != "floor":
        assert all(o.reason for o in ctx.offers)
        if event == "footpath":
            assert "approach path" in ctx.detail
        else:
            assert not kitchen.unloaded
        return
    assert kitchen.unloaded and ctx.state == "ready" and ctx.revision != interrupted
    assert "dropped" in ctx.possession.detail and ctx.possession.state == "lost"
    assert [o.target for o in ctx.objects if o.collections] == [LEFT.name]
    assert not any(o.verb == "recover" for o in ctx.offers)
    with pytest.raises(ValueError, match="floor"):
        ctx.resolve(RIGHT_ACTION, ctx.revision)
    with pytest.raises(ValueError, match="expired"):
        ctx.resolve(Action(verb="pick", target=LEFT.name), interrupted)
    request = Action(verb="pick", target=LEFT.name)
    assert ctx.resolve(request, ctx.revision)
    program = area.prepare(request, _neutral(), _neutral(), 1.04, 0.25, 1)
    assert isinstance(program, TinTransfer)
    second = ProgramExecution(program, "map", 1.04, area.digest)
    area.start(request, second)
    area.observe(_dropped(101.06), 1.06, 101.06)
    assert area.fresh(1.06).observation.object_position[0] == LEFT.x
    area.observe(_dropped(101.08, near=True), 1.08, 101.08)
    with pytest.raises(ValueError, match="no longer clear"):
        area.fresh(1.08)


@pytest.mark.parametrize("event", ["air", "early_support", "miss"])
@pytest.mark.parametrize("tin", [LEFT, RIGHT])
def test_finish_setdown_slowly_without_driving_into_early_support(event: str, tin: Tin) -> None:
    area = ready()
    _, program = _hold(area, tin)
    program.choose(f"{tin.name}_out")
    _phase(program, "move")
    neutral = _neutral()
    wrists = KeypointPoses(neutral.positions[4:6], neutral.orientations[4:6])
    assert program.destination is not None
    goal = program.destination.copy()
    reading = ObjectObservation(
        1,
        tuple(goal + np.array([0.0, 0.0, 0.062])),
        (16, 0) if tin is LEFT else (0, 16),
        0,
        0.062,
        robot_force=32,
    )
    upper = program.step(1, wrists, settled=True, observation=reading)
    assert upper and isinstance(upper.walk, PlantedFeet)
    now = program.reference_end + 0.43
    if event == "early_support":
        reading = replace(
            reading, time=now, object_position=tuple(goal), support_force=1.8, clearance=0.0006
        )
        assert program.step(now, wrists, settled=True, observation=reading) is None
        assert program.phase == "place"
        return
    if event == "miss":
        goal[0] += 0.034
    reading = replace(
        reading, time=now, object_position=tuple(goal + np.array([0, 0, 0.009])), clearance=0.009
    )
    if event == "miss":
        with pytest.raises(ValueError, match="missed"):
            program.step(now, wrists, settled=True, observation=reading)
        return
    final = program.step(now, wrists, settled=True, observation=reading)
    assert final and final.correction and final.duration == 2.7
    assert final.walk is upper.walk and program.openings[tin.hand] == 0.668
    delta = np.zeros_like(upper.target.positions)
    delta[tin.hand, 2] = -0.022 if tin is LEFT else -0.017
    np.testing.assert_allclose(final.target.positions, upper.target.positions + delta)


@pytest.mark.parametrize("tin", [LEFT, RIGHT])
@pytest.mark.parametrize("location", ["table", "counter", "aisle", "clutter", "lost", "stale"])
def test_walking_replaces_the_original_spots_with_a_measured_landing(
    tin: Tin, location: str
) -> None:
    kitchen = KitchenActions(None, MODEL_DIR)
    area = kitchen.tins
    for i in range(26):
        t = i * 0.02
        for item in (RIGHT, LEFT):
            kitchen.observe(tin_sample(item, 100 + t), t, 100 + t, EDGE.root)
    run, transfer = _hold(area, tin)
    assert kitchen.begin_walk()
    assert not kitchen.unloaded and kitchen.carry is transfer
    root = np.array([-1.0, 1.94, 0.77])
    target = {
        "counter": (-1.0, 2.44, 1.05),
        "aisle": (-1.0, 1.35, 0.90),
        "clutter": (-1.30, 0.17, 0.91),
    }.get(location, (-0.94, 0.20, 0.88))
    sample = tin_sample(
        tin, 100.54, hand="right" if tin.hand else "left", pinch=location != "lost", support=0.0
    )
    moved = sample.model_copy(
        update={
            "snapshot": sample.snapshot.model_copy(update={"pose": (*target, 0.0, 0.0, 0.0, 1.0)})
        }
    )
    other = LEFT if tin is RIGHT else RIGHT
    kitchen.observe_frame(
        KitchenFrame(objects=(moved, tin_sample(other, 100.54))), 0.54, 100.54, root
    )
    menu = kitchen.context(0.54, root, QUAT, None)
    assert kitchen.active is area
    assert not any(o.target in tin.destinations.values() for o in menu.offers)
    if location == "lost":
        with pytest.raises(ValueError, match="Grasp interrupted"):
            area.fresh(0.54)
        assert all(o.reason for o in menu.offers)
        return
    if location == "stale":
        assert all(o.reason for o in kitchen.context(0.8, root, QUAT, None).offers)
        return
    if location in ("clutter", "aisle"):
        assert all(o.reason for o in menu.offers)
        assert ("Move clear" if location == "clutter" else "Move the tin") in menu.detail
        assert run.running and transfer.waiting and area.drive_reason is None
        return
    choices = [o for o in menu.offers if not o.reason]
    assert len(choices) == (3 if location == "counter" else 1)
    offer = choices[0]
    assert offer.verb == "place" and offer.position is not None
    # The 20 mm grid snaps the compensated right-hand descent to the next patch.
    depth = (0.04 if tin is LEFT else 0.02) if location == "counter" else 0
    assert offer.position[:2] == pytest.approx((target[0], target[1] + depth))
    assert offer.position[2] == pytest.approx(0.9685 if location == "counter" else 0.776)
    action = Action(verb="place", target=offer.target)
    with pytest.raises(ValueError, match="moved"):
        area.prepare(
            Action(verb="place", target=tin.name + "_out"), _neutral(), _neutral(), 0.54, 0.25, 1
        )
    assert area.prepare(action, _neutral(), _neutral(), 0.54, 0.25, 1) is None
    area.start(action, run)
    run.observation = area.fresh(0.54).observation
    update = run.advance(0.54, _neutral())
    assert update and update.walk is None and transfer.phase == "place"
    assert area.drive_reason and transfer.openings[tin.hand] < 1
    assert transfer.destination is not None
    np.testing.assert_array_equal(transfer.destination, offer.position)


def test_walk_interruption_requires_new_input() -> None:
    kitchen = KitchenActions(None, MODEL_DIR)
    area = kitchen.tins
    for i in range(26):
        t = i * 0.02
        for item in (RIGHT, LEFT):
            kitchen.observe(tin_sample(item, 100 + t), t, 100 + t, EDGE.root)
    run, _ = _hold(area, RIGHT)
    assert kitchen.begin_walk()
    assert kitchen.check_drive(True, 0.53, 0.15) is None
    run.cancel("Stopped while carrying", 0.54)
    area.refresh()
    assert kitchen.check_drive(True, 0.55, 0.15) == "Release drive before walking"
    assert kitchen.check_drive(False, 0.56, 0.15) is None
    assert kitchen.check_drive(True, 0.57, 0.15) is None


def test_last_receipt_survives_a_change_of_work_area() -> None:
    kitchen = KitchenActions(None, MODEL_DIR)
    for i in range(26):
        t = i * 0.02
        for item in (RIGHT, LEFT):
            kitchen.observe(tin_sample(item, 100 + t), t, 100 + t, EDGE.root)
    area = kitchen.tins
    run = ProgramExecution(RIGHT.slide(_neutral(), (RIGHT.x, 0.17, 0.777)), "map", 0.5, area.digest)
    receipt = kitchen.start(RIGHT_ACTION, run)
    area.touched = True
    for i in range(26):
        t = 0.52 + i * 0.02
        for item in (RIGHT, LEFT):
            kitchen.observe(
                tin_sample(item, 100 + t, shift=0.1 if item is RIGHT else 0.0),
                t,
                100 + t,
                EDGE.root,
            )
    run.state = "completed"
    actual = _neutral()
    actual.positions[0] = EDGE.root
    actual.orientations[0] = QUAT
    actual.positions[4:6] = run.program.stages[-1].target.positions[:2]
    area.refresh(actual)
    assert area.current and area.current.state == "succeeded"
    kitchen.observe(tin_sample(RIGHT, 101.04, shift=0.1), 1.04, 101.04, np.zeros(3))
    assert kitchen.active is kitchen.totes
    menu = kitchen.context(1.04, np.zeros(3), QUAT, None)
    assert menu.current and menu.current.id == receipt.id and menu.current.state == "succeeded"
    assert all(o.target != RIGHT.name for o in menu.offers)


@pytest.mark.parametrize("tin", [LEFT, RIGHT])
def test_carried_tin_needs_sustained_support_on_the_new_surface(tin: Tin) -> None:
    area = ready()
    run, transfer = _hold(area, tin)
    assert run.observation is not None
    goal = np.array([-1.0, 2.44, 0.9685])
    transfer.carried = True
    transfer.land(_neutral(), _neutral(), goal)
    _phase(transfer, "place")
    previous = run.observation
    # The first contact is interrupted just before the release decision.
    # A fresh interval of continuous support must start after that gap.
    transfer.reference_end = 0.30
    for i in range(16):
        t = 0.54 + 0.02 * i
        support = 0.0 if i == 6 else 1.9
        run.observation = replace(
            previous,
            time=t,
            support_force=support,
            object_position=(-1.0, 2.44, 0.9685),
            clearance=0.0 if support else 0.002,
        )
        run.advance(t, _neutral())
        if i < 13:
            assert transfer.phase == "place" and transfer.openings[tin.hand] < 1.0
    assert run.running and transfer.phase == "release"


@pytest.mark.parametrize(
    ("pinched", "load", "reason"),
    [
        (False, 0, "Opposing grip"),
        (True, 1.5, "surface contact"),
    ],
)
def test_loss_freezes_first_capture_and_blocks_place(
    pinched: bool, load: float, reason: str
) -> None:
    area = ready()
    execution, program = _hold(area, RIGHT)
    program.carried = True
    receipt = area.current
    area.commanded_finger_m = 0.0095
    area.measured_finger_m = 0.0102
    area.observe(
        tin_sample(RIGHT, 100.54, hand="right", pinch=pinched, support=load, lift=0.052),
        0.54,
        100.54,
    )
    area.observe(
        tin_sample(RIGHT, 100.56, hand="right", pinch=True, support=0, lift=0.052), 0.56, 100.56
    )
    with pytest.raises(ValueError, match=reason) as info:
        area.fresh(0.56)
    execution.cancel(str(info.value), 0.56)
    area.refresh()
    menu = area.context(0.56, EDGE.root, QUAT, None)
    assert receipt and menu.current == receipt and receipt.state == "succeeded"
    evidence = menu.possession
    assert evidence and evidence.state == "unconfirmed"
    assert evidence.observed_at == pytest.approx(0.54)
    assert evidence.support_n == load
    assert evidence.grip_n == (4.2 if pinched else 0)
    assert evidence.measured_finger_m == 0.0102 and evidence.commanded_finger_m == 0.0095
    assert all(o.reason for o in menu.offers if o.verb == "place")
    with pytest.raises(ValueError, match=reason):
        menu.resolve(
            Action(verb="place", target=RIGHT.destinations["original_spot"]), menu.revision
        )


def test_upright_drop_on_table_releases_only_after_sustained_separation() -> None:
    area = ready()
    run, _ = _hold(area, RIGHT)
    receipt = area.current
    run.cancel("Grasp interrupted. Opposing grip 0.0 N below 3 N", 0.53)
    area.refresh()
    for i in range(51):
        t = 0.54 + 0.02 * i
        # The first half-second is supported, but still inside the fingers.
        area.observe(
            tin_sample(RIGHT, 100 + t, hand="right" if i < 25 else "", pinch=i < 25), t, 100 + t
        )
        area.observe(tin_sample(LEFT, 100 + t), t, 100 + t)
        if i < 47:
            assert area.state == "interrupted"
    menu = area.context(1.54, EDGE.root, QUAT, None)
    assert menu.current == receipt and menu.possession and menu.possession.state == "lost"
    assert menu.resolve(Action(verb="pick", target=RIGHT.name), menu.revision)
    assert menu.resolve(Action(verb="pick", target=LEFT.name), menu.revision)
    assert not run.running


@pytest.mark.parametrize("across,short", [(0.0108, 0.002), (0.01526, -0.0112)])
def test_return_from_the_aisle_keeps_the_left_palm_clear_of_the_near_rim(
    across: float, short: float
) -> None:
    area = ready()
    _, program = _lift(area, LEFT)
    _phase(program, "reach")
    sample = area.latest[LEFT.name].observation
    wrists = KeypointPoses(np.zeros((2, 3)), np.tile([1.0, 0, 0, 0], (2, 1)))
    # In a walking replay the left palm struck the near lip, even
    # though both fingers were clear at the end of the approach.
    wrists.positions[0] = np.asarray(program.pickup) + np.array([across - 0.158, short, 0.120])
    lower = program.step(0.5, wrists, settled=True, observation=sample)
    assert lower and isinstance(lower.walk, PlantedFeet) and program.openings == (1, 1)
    delta = lower.target.positions - program.stages[program.index].target.positions
    np.testing.assert_allclose(delta[0], [0.0, 0.0, 0.036])
    np.testing.assert_allclose(delta[1:], 0)
    # The measured palm, rather than the earlier torso offset, now
    # determines the final correction. Both feet stay in the same stance.
    now = program.reference_end + 0.45
    rotation = Rotation.from_euler("ZY", [-90, 54], degrees=True)
    wrists.orientations[0] = rotation.as_quat(scalar_first=True)
    wrists.positions[0] = (
        sample.object_position
        - rotation.apply([0.184, 0, -0.016])
        + np.array([0.005, -0.016, 0.022])
    )
    final = program.step(now, wrists, settled=True, observation=replace(sample, time=now))
    assert final and final.correction and final.walk is lower.walk
    np.testing.assert_allclose(
        final.target.positions[0] - lower.target.positions[0], [-0.004, 0.0128, -0.0248], atol=1e-8
    )
    assert program.phase == "lower" and program.openings == (1, 1)


@pytest.mark.parametrize("event", ["centred", "still_deep", "contact"])
def test_open_jaws_clear_the_palm_before_closing(event: str) -> None:
    area = ready()
    _, program = _lift(area, RIGHT)
    _phase(program, "lower")
    neutral = _neutral()
    wrists = KeypointPoses(neutral.positions[4:6].copy(), neutral.orientations[4:6].copy())
    sample = area.latest[RIGHT.name].observation
    # In a replay the can was centred laterally but only 149 mm along
    # the finger plane. The base of the gripper hit the rim on release.
    rotation = Rotation.from_euler("ZY", [-90, 49.5], degrees=True)
    wrists.orientations[1] = rotation.as_quat(scalar_first=True)
    wrists.positions[1] = sample.object_position - rotation.apply([0.176, 0.00025, -0.02324])
    if event == "contact":
        with pytest.raises(ValueError, match="palm"):
            program.step(0.5, wrists, settled=True, observation=replace(sample, robot_force=0.8))
        assert program.phase == "lower" and program.openings == (1, 1)
        return
    before = program.stages[program.index].target
    trim = program.step(0.5, wrists, settled=True, observation=sample)
    assert trim and trim.correction and program.openings == (1, 1)
    shift = trim.target.positions - before.positions
    assert 0.005 < shift[1, 1] < 0.008
    assert shift[1, 2] == 0
    np.testing.assert_array_equal(shift[[0, 2]], 0)
    now = program.reference_end + 0.44
    sample = replace(sample, time=now)
    if event == "still_deep":
        with pytest.raises(ValueError, match="palm"):
            program.step(now, wrists, settled=True, observation=sample)
        assert program.phase == "lower" and program.openings == (1, 1)
        return
    wrists.positions[1] += shift[1]
    close = program.step(now, wrists, settled=True, observation=sample)
    assert close and close.walk is trim.walk and program.phase == "close"
    np.testing.assert_allclose(close.target.positions, trim.target.positions)


@pytest.mark.parametrize("event", ["centred", "still_shallow", "touched", "steep", "return"])
def test_open_jaws_reserve_fingertip_margin_before_carrying(event: str) -> None:
    area = ready()
    _, program = _lift(area, RIGHT)
    _phase(program, "lower")
    neutral = _neutral()
    wrists = KeypointPoses(neutral.positions[4:6].copy(), neutral.orientations[4:6].copy())
    sample = area.latest[RIGHT.name].observation
    # In the failing replay the cylinder looked centred from the side but
    # intersected the jaw plane 173 mm from the wrist, near the end of the pad.
    rotation = Rotation.from_euler("ZY", [-90, 90 if event == "steep" else 50], degrees=True)
    wrists.orientations[1] = rotation.as_quat(scalar_first=True)
    relative = [0.195, 0.010, -0.003] if event == "return" else [0.185, 0.003, -0.010]
    wrists.positions[1] = sample.object_position - rotation.apply(relative)
    if event in ("steep", "touched"):
        sample = replace(sample, robot_force=0.25 if event == "touched" else 0)
        with pytest.raises(ValueError, match="fingertip|too steep"):
            program.step(0.5, wrists, settled=True, observation=sample)
        assert program.openings == (1, 1)
        return
    before = program.stages[program.index].target
    trim = program.step(0.5, wrists, settled=True, observation=sample)
    assert trim and trim.correction and program.openings == (1, 1)
    shift = trim.target.positions - before.positions
    if event == "return":
        assert 0.020 < np.linalg.norm(shift[1]) <= 0.025001
        assert shift[1, 0] > 0 and shift[1, 1] < 0
    else:
        assert -0.015 < shift[1, 1] < -0.013
        assert shift[1, 0] == pytest.approx(0.003)
    assert shift[1, 2] == 0
    now = program.reference_end + 0.44
    sample = replace(sample, time=now)
    if event == "still_shallow":
        with pytest.raises(ValueError, match="fingertip"):
            program.step(now, wrists, settled=True, observation=sample)
        assert program.phase == "lower" and program.openings == (1, 1)
        return
    wrists.positions[1] += shift[1]
    close = program.step(now, wrists, settled=True, observation=sample)
    assert close and close.walk is trim.walk and program.phase == "close"
    np.testing.assert_allclose(close.target.positions, trim.target.positions)


def test_place_keeps_confirmed_patch_across_sway_but_rejects_a_new_location() -> None:
    area = ready()
    _, program = _hold(area, RIGHT)
    program.carried = True
    root = np.array([-1.24, 1.95, 0.78])

    def sample(t: float, x: float) -> None:
        held = tin_sample(RIGHT, 100 + t, hand="right", pinch=True, support=0)
        snapshot = held.snapshot.model_copy(update={"pose": (x, 2.353, 1.104, 0, 0, 0, 1)})
        area.observe(held.model_copy(update={"snapshot": snapshot}), t, 100 + t)
        area.observe(tin_sample(LEFT, 100 + t), t, 100 + t)

    # Live run 5b8d jittered across -1.150 while the operator pressed X.
    sample(0.54, -1.154)
    first = area.context(0.54, root, QUAT, None)
    place = next(offer for offer in first.offers if not offer.reason)
    assert place.position == pytest.approx((-1.16, 2.38, 0.9685))
    action = Action(verb="place", target=place.target)
    sample(0.56, -1.1497)
    assert (
        area.context(0.56, root, QUAT, None).resolve(action, first.revision).position
        == place.position
    )
    sample(0.58, -1.112)
    with pytest.raises(ValueError, match="moved"):
        area.prepare(action, _neutral(), _neutral(), 0.58, 0.25, 1)
    assert program.waiting and program.destination is None
    with pytest.raises(ValueError, match="unavailable"):
        area.context(0.58, root, QUAT, None).resolve(action, first.revision)


@pytest.mark.parametrize(
    ("gap", "tilt", "dz"),
    [
        (0.12, 1, 0.026),
        (0.12, 4, 0.015),
        (0.12, 5, 0.0),
        (0.067, 6, 0.0),
        (0.095, 1, 0.012),
        (0.02, 2, 0.007),
    ],
)
def test_loaded_counter_descent_limits_pitch_and_final_contact_speed(
    gap: float,
    tilt: float,
    dz: float,
) -> None:
    area = ready()
    run, transfer = _hold(area, RIGHT)
    assert run.observation
    goal = np.asarray([-1.14, 2.36, 0.9685])
    transfer.carried = True
    transfer.land(_neutral(), _neutral(), goal)
    request = area.start(Action(verb="place", target="tin_1/here/-57/118"), run)
    _phase(transfer, "place")
    sample = replace(
        run.observation,
        time=0.56,
        object_position=tuple(goal + np.array([0.010, 0, gap])),
        object_orientation=tuple(
            Rotation.from_euler("x", tilt, degrees=True).as_quat(scalar_first=True)
        ),
        support_force=0,
        clearance=gap,
    )
    neutral = _neutral()
    wrists = KeypointPoses(neutral.positions[4:6], neutral.orientations[4:6])
    correction = transfer.step(0.56, wrists, settled=True, observation=sample)
    assert correction and correction.correction
    dx = -0.006 if gap > 0.035 and dz else 0
    dy = -0.0084 if gap > 0.035 and dz else 0
    angle = Rotation.from_quat(correction.target.orientations[1], scalar_first=True)
    if not dz:
        assert angle.as_rotvec()[0] < -0.06
    # The wrist moves as it levels. Check the requested displacement
    # of the cylinder, including a pure rotation with no translation.
    offset = np.array([0.18, 0.0, -0.015])
    centre = correction.target.positions[1] + angle.apply(offset)
    np.testing.assert_allclose(centre - offset, (dx, dy, -dz), atol=1e-10)
    assert transfer.phase == "place" and transfer.openings[1] < 1
    run.cancel("Tin tipped past 8°", 0.57)
    area.refresh()
    assert area.possession and area.possession.observed_action_id == request.id
    assert area.possession.pickup.state == "succeeded" and area.possession.state == "unconfirmed"


def test_hand_is_empty_during_withdrawal_even_if_stance_fails() -> None:
    area = ready()
    run, transfer = _hold(area, RIGHT)
    pickup = area.current
    transfer.choose("tin_1_home")
    placement = area.start(Action(verb="place", target="tin_1_home"), run)
    _phase(transfer, "release")
    for tin in (RIGHT, LEFT):
        area.observe(tin_sample(tin, 100.54), 0.54, 100.54)
    run.observation = area.fresh(0.54).observation
    run.advance(0.54, _neutral())
    area.refresh()
    withdrawing = area.current
    assert withdrawing and withdrawing.phase == "retract" and withdrawing.state == "running"
    release = area.possession
    assert release and release.pickup == pickup and release.observed_action_id == placement.id
    assert (
        release.state == "released"
        and release.grip_n == 0
        and release.support_n == pytest.approx(1.86)
    )
    run.cancel("Stopped while withdrawing", 0.56)
    area.refresh()
    assert area.possession == release
    assert area.current and area.current.state == "cancelled"


@pytest.mark.parametrize("load", [1.86, 7.0])
def test_stopped_counter_pinch_requires_support_before_opening(load: float) -> None:
    area = TinActions()
    root = np.array([-1.26, 1.836, 0.77])
    heading = Rotation.from_euler("z", 90, degrees=True).as_quat(scalar_first=True)

    def observe(t: float, support: float, hand: str = "") -> None:
        obj = tin_sample(RIGHT, 100 + t, hand=hand, pinch=bool(hand), support=support)
        snapshot = obj.snapshot.model_copy(update={"pose": (-1.17, 2.38, 0.9691, 0, 0, 0, 1)})
        area.observe(obj.model_copy(update={"snapshot": snapshot}), t, 100 + t)
        area.observe(tin_sample(LEFT, 100 + t), t, 100 + t)

    for i in range(26):
        observe(i * 0.02, 1.86)
    menu = area.context(0.5, root, heading, None)
    action = Action(verb="pick", target=RIGHT.name)
    menu.resolve(action, menu.revision)
    program = area.prepare(action, _neutral(), _neutral(), 0.5, 0.25, 1)
    assert isinstance(program, TinTransfer)
    run = ProgramExecution(program, "map", 0.5, area.digest)
    area.start(action, run)
    _phase(program, "close")
    observe(0.52, 13.4, "right")
    with pytest.raises(ValueError, match="13.4 N exceeded 12 N during close") as err:
        area.fresh(0.52)
    run.cancel(str(err.value), 0.52)
    area.refresh()
    for i in range(26):
        observe(0.54 + i * 0.02, load, "right")
    menu = area.context(1.04, root, heading, None)
    assert menu.state == "interrupted" and not run.running
    assert menu.current and menu.current.state == "cancelled"
    assert menu.possession is None
    if load > 6:
        assert all(o.reason for o in menu.offers)
        return
    enabled = [o for o in menu.offers if not o.reason]
    assert len(enabled) == 1 and enabled[0].verb == "recover"
    assert enabled[0].object_name == "Kitchen counter"


@pytest.mark.parametrize("offset", [-0.022, -0.012, 0.012])
@pytest.mark.parametrize("tilt", [-3, 0, 3])
def test_left_counter_approach_limits_final_descent_without_sweeping_the_rim(
    offset: float, tilt: float
) -> None:
    area = ready()
    run, transfer = _hold(area, LEFT)
    assert run.observation
    goal = np.asarray([-1.40, 2.40, 0.9685])
    transfer.carried = True
    transfer.land(_neutral(), _neutral(), goal)
    area.start(Action(verb="place", target="tin_2/here/-70/120"), run)
    _phase(transfer, "place")
    sample = replace(
        run.observation,
        time=0.56,
        object_position=tuple(goal + np.array([0.010, offset, 0.012])),
        object_orientation=tuple(
            Rotation.from_euler("y", tilt, degrees=True).as_quat(scalar_first=True)
        ),
        support_force=0,
        clearance=0.012,
    )
    neutral = _neutral()
    wrists = KeypointPoses(neutral.positions[4:6], neutral.orientations[4:6])
    correction = transfer.step(0.56, wrists, settled=True, observation=sample)
    assert correction and correction.correction
    # Levelling the left wrist must not sweep the cylinder across the patch.
    angle = Rotation.from_quat(correction.target.orientations[0], scalar_first=True)
    offset_in_hand = np.array([0.18, 0.0, -0.015])
    centre = correction.target.positions[0] + angle.apply(offset_in_hand)
    # Just inside the rear edge there is no margin for the drift on release.
    xy = (-0.010, 0.009) if offset < -0.020 else (0.0, 0.0)
    np.testing.assert_allclose(centre - offset_in_hand, (*xy, -0.003), atol=1e-10)
    assert transfer.phase == "place" and transfer.openings[0] < 1
