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
from dimos.control.holosoma.policy import KeypointPoses
from dimos.robot.unitree.g1.kitchen_actions import KitchenActions
from dimos.robot.unitree.g1.manipulation import ProgramExecution
from dimos.robot.unitree.g1.tin_actions import TinActions
from dimos.robot.unitree.g1.tin_program import AWAY, EDGE, LEFT, RIGHT, Tin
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
    tilt: float = 0.0,
    clutter: bool = False,
) -> KitchenObject:
    path = "/apartment/" + tin.name
    x = tin.x + tin.direction * shift
    point = (x, 0.17, 0.777)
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
                normal_force_n=4.2,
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
    run = ProgramExecution(program, "map", 0.5, area.digest)
    area.start(RIGHT_ACTION, run)
    return run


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
    assert all(offer.reason for offer in ctx.offers)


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
    assert all(offer.reason for offer in ctx.offers)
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
        assert ctx.offers[0].verb == "approach"
        with pytest.raises(ValueError, match="Line up"):
            ctx.resolve(RIGHT_ACTION, ctx.revision)
    with pytest.raises(ValueError, match="expired"):
        area.fresh(0.61)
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


@pytest.mark.parametrize("final_depth,expected", [(0.7508, "succeeded"), (0.7541, "failed")])
def test_wait_out_the_final_step_before_testing_tin_reach(
    final_depth: float, expected: str
) -> None:
    # Desktop trace 3c6f reached 0.7551 m before settling near 0.751 m.
    area = ready()
    request = Action(verb="approach", target="tins")
    start = _neutral()
    start.positions[:] = AWAY.root
    start.orientations[:] = QUAT
    program = area.prepare(request, start, _neutral(), 0.50, 0.25, 1.0)
    run = ProgramExecution(program, "map", 0.50, area.digest)
    area.start(request, run)
    assert len(program.stages) == 1
    assert run.advance(0.50, start)
    end = program.reference_end
    here = _neutral()
    here.positions[4:6] = program.stages[-1].target.positions[:2]
    here.positions[0] = EDGE.root
    here.orientations[0] = QUAT
    t = 0.50
    while t < end + 1:
        t += 0.02
        here.positions[0, 1] = 0.7551 if t < end + 0.55 else final_depth
        for tin in (LEFT, RIGHT):
            area.observe(tin_sample(tin, 100 + t), t, 100 + t)
        area.fresh(t)
        run.advance(t, here)
        area.refresh(here)
        if t < end + 0.55:
            assert run.running
    assert area.current is not None
    assert area.current.state == expected
    if expected == "failed":
        assert "1.1 mm too far" in area.current.detail
