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
from dimos.robot.unitree.g1.test_tin_actions import QUAT, _neutral, _phase, ready, tin_sample
from dimos.robot.unitree.g1.tin_actions import TinActions
from dimos.robot.unitree.g1.tin_program import EDGE, LEFT, RIGHT, Tin, TinTransfer
from dimos.robot.unitree.g1.tote_walk import PickupSteps, PlantedFeet
from dimos.simulation.scenes.kitchen_living.observations import (
    KitchenFrame,
    KitchenObject,
)
from dimos.spec.actions import Action


def _at(
    tin: Tin,
    when: float,
    point: tuple[float, float, float],
    *,
    sideways: bool = False,
    other: tuple[float, float, float] | None = None,
) -> KitchenObject:
    message = tin_sample(tin, 100 + when, tilt=90 if sideways else 0)
    snapshot = message.snapshot
    snapshot = snapshot.model_copy(
        update={
            "pose": (*point, *snapshot.pose[3:]),
            "contacts": tuple(c.model_copy(update={"point": point}) for c in snapshot.contacts),
        }
    )
    nearby = message.neighbors
    if other is not None:
        assert nearby
        nearby = (nearby[0].model_copy(update={"position": other}),)
    return message.model_copy(update={"snapshot": snapshot, "neighbors": nearby})


@pytest.mark.parametrize("tin", [LEFT, RIGHT])
@pytest.mark.parametrize("left", [False, True])
@pytest.mark.parametrize("counter", [False, True])
@pytest.mark.parametrize("sideways", [False, True])
def test_same_pick_uses_pose_for_hand_and_stance(
    tin: Tin, left: bool, counter: bool, sideways: bool
) -> None:
    other = LEFT if tin is RIGHT else RIGHT
    kitchen = KitchenActions(None, MODEL_DIR)
    root = np.array([-1.02, 1.86 if counter else 0.75, 0.77])
    heading = np.pi / 2 if counter else -np.pi / 2
    rotation = Rotation.from_euler("z", heading)
    quat = rotation.as_quat(scalar_first=True)
    target = root + rotation.apply([0.544, 0.09 if left else -0.09, 0])
    target[2] = (0.9125 if counter else 0.72) + (0.0341 if sideways else 0.0566)
    point = (target[0], target[1], target[2])
    neighbor = (-1.63, 0.18, 0.7766)
    for n in range(26):
        t = 0.02 * n
        kitchen.observe_frame(
            KitchenFrame(
                objects=(
                    _at(tin, t, point, sideways=sideways, other=neighbor),
                    _at(other, t, neighbor, other=point),
                )
            ),
            t,
            100 + t,
            root,
        )
    menu = kitchen.context(0.5, root, quat, None)
    action = Action(verb="pick", target=tin.name)
    if sideways and counter and left:
        # The high counter has clearance for the right wrist only.
        offer = next(o for o in menu.offers if o.verb == "pick" and o.target == tin.name)
        assert offer.reason and offer.via == Action(verb="approach", target=tin.name)
        line_up = menu.resolve(offer.via, menu.revision)
        assert line_up.footprint and line_up.position
        root[:2] = line_up.position[:2]
        menu = kitchen.context(0.5, root, quat, None)
        left = False
    choice = menu.resolve(action, menu.revision)
    assert choice.method and ("Left" if left else "Right") in choice.method
    assert ("sideways" if sideways else "upright") in choice.method
    assert choice.position == pytest.approx(point)
    if not counter and not sideways:
        outward = next(o for o in menu.offers if o.target == f"{tin.name}_out")
        assert outward.position and outward.position[0] == pytest.approx(
            point[0] + (0.08 if left else -0.08)
        )
        assert outward.object_name == ("Left spot" if left else "Right spot")
    assert not kitchen.tins.execution
    program = kitchen.prepare(action, _neutral(), _neutral(), _neutral(), 0.5, 0.25, 1)
    assert isinstance(program, TinTransfer)
    assert program.tin.name == tin.name and program.tin.hand == int(not left)
    assert program.pickup == pytest.approx(point)
    np.testing.assert_allclose(program.grasp.station.root, root)
    kitchen.start(action, ProgramExecution(program, "map", 0.5, kitchen.tins.digest))
    assert kitchen.tins.selected == program.tin
    assert kitchen.tins.fresh(0.5).observation.object_position == point


def test_recheck_binding_after_swap_and_detect_clutter_before_entry() -> None:
    area = ready()
    action = Action(verb="pick", target=RIGHT.name)
    before = area.context(0.5, EDGE.root, QUAT, None)
    assert "Right" in str(before.resolve(action, before.revision).method)
    right, left = (RIGHT.x, 0.17, 0.777), (LEFT.x, 0.17, 0.777)
    area.observe(_at(RIGHT, 0.52, left, other=right), 0.52, 100.52)
    area.observe(_at(LEFT, 0.52, right, other=left), 0.52, 100.52)
    after = area.context(0.52, EDGE.root, QUAT, None)
    with pytest.raises(ValueError, match="expired"):
        after.resolve(action, before.revision)
    assert "Left" in str(after.resolve(action, after.revision).method)
    area.observe(_at(RIGHT, 0.54, left, other=(LEFT.x, 0.28, 0.85)), 0.54, 100.54)
    blocked = area.context(0.54, EDGE.root, QUAT, None)
    with pytest.raises(ValueError, match="blocked"):
        blocked.resolve(action, blocked.revision)
    assert area.execution is None


@pytest.mark.parametrize("residual", [0.001, 0.014])
def test_counter_pick_centres_the_open_hand_without_taking_another_step(residual: float) -> None:
    area = TinActions()
    rotation = Rotation.from_euler("z", 90, degrees=True)
    root = np.array([-1.26, 1.836, 0.77])
    point = (-1.17, 2.38, 0.9691)
    for i in range(26):
        t = i * 0.02
        area.observe(_at(LEFT, t, point), t, 100 + t)
        area.observe(tin_sample(RIGHT, 100 + t), t, 100 + t)
    # Tin 2 started on the left. From here the right hand has the shorter approach.
    menu = area.context(0.5, root, rotation.as_quat(scalar_first=True), None)
    action = Action(verb="pick", target=LEFT.name)
    menu.resolve(action, menu.revision)
    neutral = _neutral()
    program = area.prepare(action, neutral, neutral, 0.5, 0.25, 1)
    assert isinstance(program, TinTransfer) and program.tin.hand == RIGHT.hand
    wrists = KeypointPoses(neutral.positions[4:6].copy(), neutral.orientations[4:6].copy())
    sample = area.latest[LEFT.name].observation
    _phase(program, "raise")
    reach = program.step(0.5, wrists, settled=True, observation=sample)
    assert reach and isinstance(reach.walk, PickupSteps)
    stance = reach.walk.stance(reach.target)
    assert 0.38 < point[1] - stance.center[1] < 0.41

    _phase(program, "lower")
    wrists.orientations[1] = rotation.as_quat(scalar_first=True)
    wrists.positions[1] = point - rotation.apply([0.181, 0.006, 0.0])
    before = program.stages[program.index].target
    trim = program.step(0.52, wrists, settled=True, observation=replace(sample, time=0.52))
    assert trim and trim.correction and isinstance(trim.walk, PlantedFeet)
    np.testing.assert_allclose(trim.walk.targets, stance.targets)
    assert program.openings == (1, 1) and program.phase == "lower"
    shift = trim.target.positions - before.positions
    assert -0.006 < shift[1, 0] < -0.004
    np.testing.assert_allclose(shift[[0, 2]], 0)
    now = program.reference_end + 0.44
    sample = replace(sample, time=now)
    wrists.positions[1] = point - rotation.apply([0.181, residual, 0.0])
    if residual > 0.011:
        with pytest.raises(ValueError, match="off centre"):
            program.step(now, wrists, settled=True, observation=sample)
        assert program.openings == (1, 1)
        return
    close = program.step(now, wrists, settled=True, observation=sample)
    assert close and close.walk is trim.walk and program.phase == "close"


def test_outward_spot_must_stay_on_the_table_after_a_moved_pick() -> None:
    area = TinActions()
    root = np.array([-2.06, 0.714, 0.77])
    for n in range(26):
        t = 0.02 * n
        area.observe(_at(LEFT, t, (-2.15, 0.17, 0.7766)), t, 100 + t)
        area.observe(tin_sample(RIGHT, 100 + t), t, 100 + t)
    menu = area.context(0.5, root, QUAT, None)
    offer = menu.resolve(Action(verb="pick", target=LEFT.name), menu.revision)
    assert offer.method and "Right hand" in offer.method
    outward = next(o for o in menu.offers if o.target == f"{LEFT.name}_out")
    assert outward.reason == "Outward spot is beyond the clear tabletop"
    assert outward.position and outward.position[0] == pytest.approx(-2.23)


@pytest.mark.parametrize("speed", [-0.002, 0.0, 0.002])
def test_counter_pick_checks_direction_of_roll_before_approaching(speed: float) -> None:
    area = TinActions()
    root = np.array([-1.26, 1.836, 0.77])
    heading = Rotation.from_euler("z", 90, degrees=True).as_quat(scalar_first=True)
    for i in range(26):
        t = i * 0.02
        obj = _at(RIGHT, t, (-1.17 + speed * t, 2.38, 0.9466), sideways=True)
        snapshot = obj.snapshot.model_copy(
            update={"velocity": (speed, 0.0, 0.0, 0.0, speed / 0.0335, 0.0)}
        )
        area.observe(obj.model_copy(update={"snapshot": snapshot}), t, 100 + t)
        area.observe(tin_sample(LEFT, 100 + t), t, 100 + t)
    menu = area.context(0.5, root, heading, None)
    action = Action(verb="pick", target=RIGHT.name)
    if speed < 0:
        assert "toward the palm" in menu.detail
        with pytest.raises(ValueError, match="toward the palm"):
            menu.resolve(action, menu.revision)
        assert not area.execution
        return
    assert menu.resolve(action, menu.revision).produces == RIGHT.held
    program = area.prepare(action, _neutral(), _neutral(), 0.5, 0.25, 1)
    assert isinstance(program, TinTransfer)
    _phase(program, "reach")
    poses = program.stages[program.index].target
    wrists = KeypointPoses(poses.positions[:2], poses.orientations[:2])
    sample = area.latest[RIGHT.name].observation
    # The tin starts moving inward after selection. Do not descend.
    sample = replace(sample, object_position=(-1.19, 2.38, 0.9466))
    with pytest.raises(ValueError, match="rolled toward the palm"):
        program.step(0.5, wrists, settled=True, observation=sample)
    assert program.phase == "reach" and program.openings == (1, 1)
