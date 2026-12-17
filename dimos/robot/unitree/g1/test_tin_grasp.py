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
from dimos.control.holosoma.reference import GlobalReference
from dimos.robot.unitree.g1.kitchen_actions import KitchenActions
from dimos.robot.unitree.g1.manipulation import ObjectObservation, ProgramExecution
from dimos.robot.unitree.g1.motion_reference import FloatArray, KeypointPoses
from dimos.robot.unitree.g1.test_tin_actions import (
    QUAT,
    _hold,
    _lift,
    _neutral,
    _phase,
    ready,
    tin_sample,
)
from dimos.robot.unitree.g1.tin_actions import TinActions
from dimos.robot.unitree.g1.tin_program import AWAY, EDGE, LEFT, RIGHT, Tin, TinTransfer
from dimos.robot.unitree.g1.tote_walk import PickupSteps, PlantedFeet
from dimos.simulation.scenes.kitchen_living.observations import (
    KitchenFrame,
    KitchenObject,
    NearbyBody,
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
    message = tin_sample(tin, 100 + when, tilt=90 if sideways else 0, position=point)
    nearby = message.neighbors
    if other is not None:
        assert nearby
        nearby = (nearby[0].model_copy(update={"position": other}),)
    return message.model_copy(update={"neighbors": nearby})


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
    expected_lead = "right" if left and not sideways and not counter else None
    assert program._approach.lead_foot == expected_lead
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


@pytest.mark.parametrize("event", ["clear", "blocked", "intrusion"])
def test_open_finger_recovery_checks_withdrawal_instead_of_sliding(event: str) -> None:
    area = ready()
    # The right hand approaches Tin 2 after Tin 1 was placed to its right.
    root = np.array([-1.12, 0.714, 0.77])
    menu = area.context(0.5, root, QUAT, None)
    pick = Action(verb="pick", target=LEFT.name)
    assert menu.resolve(pick, menu.revision)
    program = area.prepare(pick, _neutral(), _neutral(), 0.5, 0.25, 1)
    assert isinstance(program, TinTransfer) and program.tin.hand == RIGHT.hand
    run = ProgramExecution(program, "map", 0.5, area.digest)
    area.start(pick, run)
    _phase(program, "lower")
    run.cancel("Pinch off centre", 0.52)
    area.refresh()
    for i in range(26):
        t = 0.54 + 0.02 * i
        sample = tin_sample(
            LEFT, 100 + t, hand="right", finger_force=1.25, support=2.08, clutter=event == "blocked"
        )
        area.observe(sample, t, 100 + t)
        area.observe(tin_sample(RIGHT, 100 + t), t, 100 + t)
    m = area.latest[LEFT.name]
    assert program.tin.sweep_reason(m, m.observation.object_position)
    action = Action(verb="recover", target="tins")
    menu = area.context(1.04, root, QUAT, None)
    if event == "blocked":
        with pytest.raises(ValueError, match="blocked by mug"):
            menu.resolve(action, menu.revision)
        return
    assert menu.resolve(action, menu.revision).label == "Release and reset"
    start = _neutral()
    start.positions[:] = root
    start.orientations[:] = QUAT
    wrist = RIGHT.hand + 4
    start.positions[wrist] = [-1.198, 0.274, 0.92]
    recovery = area.prepare(action, start, _neutral(), 1.04, 0.25, 1, actual=start)
    assert recovery is not None
    release, unload = recovery.stages[:2]
    trim = release.target.positions - start.positions[[4, 5, 1]]
    np.testing.assert_allclose(trim[RIGHT.hand], [-0.012, 0.006, 0], atol=1e-8)
    np.testing.assert_array_equal(trim[[0, 2]], 0)
    np.testing.assert_allclose(unload.target.positions[:, :2], release.target.positions[:, :2])
    assert unload.target.positions[RIGHT.hand, 2] - release.target.positions[
        RIGHT.hand, 2
    ] == pytest.approx(0.070)
    area.start(action, ProgramExecution(recovery, "map", 1.04, area.digest))
    recovery.index = 1
    assert recovery.phase == "unload"
    area.observe(
        tin_sample(LEFT, 101.06, hand="right", finger_force=1.25, clutter=event == "intrusion"),
        1.06,
        101.06,
    )
    if event == "intrusion":
        with pytest.raises(ValueError, match="blocked by mug"):
            area.fresh(1.06)
    else:
        area.fresh(1.06)


@pytest.mark.parametrize("event", ["corrected", "miss", "pinch", "loaded", "moved", "unsupported"])
def test_single_open_finger_correction_requires_fresh_entry(event: str) -> None:
    area = ready()
    _, program = _lift(area, RIGHT)
    _phase(program, "lower")
    neutral = _neutral()
    wrists = KeypointPoses(neutral.positions[4:6].copy(), neutral.orientations[4:6].copy())
    sample = replace(area.latest[RIGHT.name].observation, robot_force=1.25, support_force=2.08)
    if event == "pinch":
        sample = replace(sample, finger_forces=(0.0, 0.7))
    if event == "loaded":
        sample = replace(sample, robot_force=3.1)
    if event == "unsupported":
        sample = replace(sample, support_force=0.0)
    if event == "moved":
        sample = replace(
            sample, object_position=tuple(np.add(sample.object_position, (0.006, 0, 0)))
        )
    rotation = Rotation.from_euler("ZY", [-90, 50], degrees=True)
    wrists.orientations[1] = rotation.as_quat(scalar_first=True)
    wrists.positions[1] = sample.object_position - rotation.apply([0.181, -0.012, -0.017])
    if event not in ("corrected", "miss"):
        with pytest.raises(ValueError, match="off centre"):
            program.step(0.5, wrists, settled=True, observation=sample)
        assert program.phase == "lower" and program.openings == (1, 1)
        return
    before = program.stages[program.index].target.positions
    update = program.step(0.5, wrists, settled=True, observation=sample)
    assert update and update.correction and isinstance(update.walk, PlantedFeet)
    shift = update.target.positions - before
    np.testing.assert_allclose(shift[1], [-0.012, 0, 0], atol=1e-8)
    np.testing.assert_array_equal(shift[[0, 2]], 0)
    assert program.openings == (1, 1)
    now = program.reference_end + 0.44
    if event == "miss":
        with pytest.raises(ValueError, match="off centre"):
            program.step(now, wrists, settled=True, observation=replace(sample, time=now))
        assert program.phase == "lower" and program.openings == (1, 1)
        return
    wrists.positions[1] += shift[1]
    result = program.step(
        now, wrists, settled=True, observation=replace(sample, time=now, robot_force=0)
    )
    assert result and not result.correction and program.phase == "close"


@pytest.mark.parametrize(
    "event", ["centred", "still_short", "tip", "contact", "moved", "unsupported", "too_far"]
)
def test_left_pinch_checks_depth_in_the_finger_plane_before_carry(event: str) -> None:
    area = ready()
    _, program = _lift(area, LEFT)
    _phase(program, "lower")
    sample = area.latest[LEFT.name].observation
    if event == "contact":
        sample = replace(sample, robot_force=0.25)
    if event == "moved":
        sample = replace(
            sample, object_position=tuple(np.add(sample.object_position, (0.006, 0, 0)))
        )
    if event == "unsupported":
        sample = replace(sample, support_force=0.0)

    # Replayed a 4 mm reach error. Only 9.8 mm short in world Y,
    # but the can was 175 mm down the fingers and tipped in the turn.
    wrists = KeypointPoses(np.zeros((2, 3)), np.tile([1.0, 0, 0, 0], (2, 1)))
    rotation = Rotation.from_euler("xyz", [2.744, 53.567, -86.981], degrees=True)
    wrists.orientations[0] = rotation.as_quat(scalar_first=True)
    wrists.positions[0] = sample.object_position - rotation.apply([0.18003, 0.00282, -0.00399])
    if event == "too_far":
        # A 16 mm miss put the projected axis beyond the correction limit.
        rotation = Rotation.from_euler("xyz", [3.307, 52.681, -87.597], degrees=True)
        wrists.orientations[0] = rotation.as_quat(scalar_first=True)
        wrists.positions[0] = sample.object_position - rotation.apply([0.18763, 0.00685, 0.00655])
    if event in ("contact", "moved", "unsupported", "too_far"):
        with pytest.raises(ValueError, match="Cannot centre"):
            program.step(0.5, wrists, settled=True, observation=sample)
        assert program.phase == "lower" and program.openings == (1, 1)
        return
    original = program.stages[program.index].target
    trim = program.step(0.5, wrists, settled=True, observation=sample)
    assert trim and trim.correction and isinstance(trim.walk, PlantedFeet)
    assert program.phase == "lower" and program.openings == (1, 1)
    delta = trim.target.positions - original.positions
    np.testing.assert_allclose(delta[0], [0.00353, -0.01381, 0.008], atol=2e-5)
    np.testing.assert_array_equal(delta[1:], 0)
    now = program.reference_end + 0.44
    sample = replace(sample, time=now)
    if event == "still_short":
        with pytest.raises(ValueError, match="Cannot centre"):
            program.step(now, wrists, settled=True, observation=sample)
        assert program.phase == "lower" and program.openings == (1, 1)
        return
    rotation = Rotation.from_euler("xyz", [2.818, 53.397, -87.831], degrees=True)
    wrists.orientations[0] = rotation.as_quat(scalar_first=True)
    if event == "tip":
        # Previously accepted. At 166 mm projected depth the last pair of
        # pad contacts can walk off the edge during the loaded pivot.
        wrists.positions[0] = sample.object_position - rotation.apply([0.17782, 0.00626, -0.00845])
        with pytest.raises(ValueError, match="Cannot centre"):
            program.step(now, wrists, settled=True, observation=sample)
        assert program.openings == (1, 1)
        return
    wrists.positions[0] = sample.object_position - rotation.apply([0.180, 0.002, -0.018])
    close = program.step(now, wrists, settled=True, observation=sample)
    assert close and close.walk is trim.walk and program.phase == "close"


@pytest.mark.parametrize("event", ["released", "cancelled", "contact"])
def test_recovery_replaces_the_stopped_grip_reading_only_after_separation(event: str) -> None:
    area = ready()
    run, transfer = _hold(area, LEFT)
    pickup = area.current
    transfer.carried = True
    pose = _neutral()
    pose.positions[:] = [-1.25, 1.94, 0.77]
    pose.orientations[:] = Rotation.from_euler("z", 82, degrees=True).as_quat(scalar_first=True)
    area.station = transfer.land(pose, _neutral(), np.array([-1.32, 2.40, 0.9685]))
    request = area.start(Action(verb="place", target="tin_2/here/-66/120"), run)
    _phase(transfer, "place")
    # 52d6 stopped outside 25 mm while still pinching on the counter.
    spot = (-1.319, 2.428, 0.9691)
    for i in range(27):
        t = 0.54 + i * 0.02
        area.observe(tin_sample(RIGHT, 100 + t), t, 100 + t)
        area.observe(tin_sample(LEFT, 100 + t, position=spot, hand="left", pinch=True), t, 100 + t)
        if i == 0:
            run.cancel("Tin missed the selected spot. Holding the grasp", t)
            area.refresh()
    stopped = area.current
    old = area.possession
    assert old and old.state == "unconfirmed" and old.observed_action_id == request.id
    action = Action(verb="recover", target="tins")
    recovery = area.prepare(action, pose, _neutral(), 1.06, 0.25, 1, actual=pose)
    assert recovery
    reset = ProgramExecution(recovery, "map", 1.06, area.digest)
    receipt = area.start(action, reset)
    for i in range(26):
        t = 1.08 + i * 0.02
        area.observe(tin_sample(RIGHT, 100 + t), t, 100 + t)
        area.observe(
            tin_sample(
                LEFT,
                100 + t,
                position=spot,
                hand="left" if event == "contact" else "",
                finger_force=0.1,
            ),
            t,
            100 + t,
        )
    pose.positions[0] = area.station.root
    pose.positions[4:6] = recovery.stages[-1].target.positions[:2]
    if event == "cancelled":
        reset.cancel("operator stop", 1.58)
    else:
        reset.state = "completed"
    area.refresh(pose)
    assert stopped and stopped.state == "cancelled" and stopped.id == request.id
    if event != "released":
        assert area.possession == old
        return
    assert area.current and area.current.state == "succeeded"
    now = area.possession
    assert now and now.state == "released" and now.pickup == pickup
    assert now.observed_action_id == receipt.id and now.observed_at > old.observed_at
    assert now.grip_n == 0 and now.support_n == pytest.approx(1.86)


def test_right_tin_returns_to_its_pickup_in_two_stages() -> None:
    area = ready()
    _, program = _hold(area, RIGHT)
    program.choose("tin_1_home")
    _phase(program, "move")
    neutral = _neutral()
    wrists = KeypointPoses(neutral.positions[4:6], neutral.orientations[4:6])
    sample = ObjectObservation(1, program.pickup, (0, 14), 0, 0.055, robot_force=28)
    above = program.step(1, wrists, settled=True, observation=sample)
    assert above and program.phase == "place"
    now = program.reference_end + 0.44
    final = program.step(
        now, wrists, settled=True, observation=replace(sample, time=now, clearance=0.011)
    )
    assert final and final.correction and program.phase == "place"
    assert above.target.positions[1, 2] - final.target.positions[1, 2] == pytest.approx(0.017)
    assert program.openings[1] < 1 and final.walk is above.walk
    # Support must persist before the opening hand unloads along its own
    # axis. The other hand, torso and stance should not move.
    for i in range(1, 161):
        t = now + i * 0.02
        release = program.step(
            t,
            wrists,
            settled=True,
            observation=replace(sample, time=t, clearance=0.0006, support_force=2.3),
        )
        if release:
            break
    assert release and program.phase == "release" and release.walk is final.walk
    delta = release.target.positions - final.target.positions
    axis = Rotation.from_quat(final.target.orientations[1], scalar_first=True)
    np.testing.assert_allclose(axis.inv().apply(delta[1]), [-0.006, 0, 0], atol=1e-8)
    np.testing.assert_array_equal(delta[[0, 2]], 0)


def test_palm_contact_during_release_disables_withdrawal_with_reason() -> None:
    area = ready()
    run, transfer = _hold(area, RIGHT)
    transfer.choose("tin_1_home")
    area.start(Action(verb="place", target="tin_1_home"), run)
    _phase(transfer, "release")
    for i in range(27):
        t = 0.54 + i * 0.02
        item = tin_sample(RIGHT, 100 + t, hand="right", finger_force=1.18, support=2.58)
        contacts = item.snapshot.contacts
        palm = contacts[-1].model_copy(
            update={"body_b": "main/right_hand/base", "normal_force_n": 0.8}
        )
        frame = item.model_copy(
            update={"snapshot": item.snapshot.model_copy(update={"contacts": (*contacts, palm)})}
        )
        area.observe(frame, t, 100 + t)
        area.observe(tin_sample(LEFT, 100 + t), t, 100 + t)
        if i == 0:
            with pytest.raises(ValueError, match="outside the selected fingers"):
                area.fresh(t)
            assert area.problem
            run.cancel(area.problem, t)
            area.refresh()
    assert area.state == "interrupted"
    menu = area.context(t, EDGE.root, QUAT, None)
    assert "0.8 N contact outside the selected fingers" in menu.detail
    with pytest.raises(ValueError, match="Withdrawal blocked"):
        menu.resolve(Action(verb="recover", target="tins"), menu.revision)


@pytest.mark.parametrize(
    "event", ["pad", "detached", "heavy", "opposing", "other", "unstable", "blocked", "tilted"]
)
def test_counter_placement_recovers_at_landing_after_release(event: str) -> None:
    area = ready()
    run, transfer = _hold(area, LEFT)
    transfer.carried = True
    # bbbd carried the left tin from the south-facing table to the north
    # counter. The hold after cancellation was 68 mm off the measured wrist.
    pose = _neutral()
    pose.positions[:] = [-1.244, 1.981, 0.776]
    pose.orientations[:] = Rotation.from_euler("z", 88.76, degrees=True).as_quat(scalar_first=True)
    pose.positions[4] = [-1.28414, 2.33939, 1.15025]
    pose.orientations[4] = Rotation.from_euler("xyz", [1.16, 54.53, 81.45], degrees=True).as_quat(
        scalar_first=True
    )
    hold = KeypointPoses(pose.positions.copy(), pose.orientations.copy())
    hold.positions[4] = [-1.24876, 2.36066, 1.0958]
    hold.positions[1] = [-1.2585, 2.0087, 0.816]
    hold.orientations[1] = Rotation.from_euler("z", 81.4, degrees=True).as_quat(scalar_first=True)
    area.observe(tin_sample(RIGHT, 100.54), 0.54, 100.54)
    area.observe(
        tin_sample(LEFT, 100.54, hand="left", pinch=True, support=0, position=(-1.28, 2.40, 1.08)),
        0.54,
        100.54,
    )
    action = Action(verb="place", target="tin_2/here/-64/122")
    assert area.prepare(action, hold, _neutral(), 0.54, 0.25, 1, actual=pose) is None
    area.start(action, run)
    spot = (-1.28143, 2.43804, 0.9691)
    _phase(transfer, "retract")
    area.observe(tin_sample(LEFT, 100.56, position=spot), 0.56, 100.56)
    area.refresh()
    assert area.possession and area.possession.state == "released"
    area.observe(
        tin_sample(LEFT, 100.58, position=spot, hand="left", finger_force=0.4), 0.58, 100.58
    )
    with pytest.raises(ValueError, match="withdrawal") as stopped:
        area.fresh(0.58)
    run.cancel(str(stopped.value), 0.58)
    area.refresh()
    for i in range(26):
        t = 0.6 + i * 0.02
        hand = "" if event == "detached" else "right" if event == "other" else "left"
        item = tin_sample(
            LEFT,
            100 + t,
            position=spot,
            hand=hand,
            finger_force={"heavy": 3.1, "opposing": 0.4}.get(event, 0.12),
            tilt=7.1 if event == "tilted" else 0.0,
            pinch=event == "opposing",
            support=0.8 if event == "unstable" and i == 7 else 1.81,
        )
        if event == "blocked":
            # Between the wrist and the tin, outside the old south-facing sweep.
            mug = NearbyBody(name="mug", position=(-1.30, 2.29, 1.0), radius_m=0.04)
            item = item.model_copy(update={"neighbors": (mug,)})
        area.observe(item, t, 100 + t)
        area.observe(tin_sample(RIGHT, 100 + t), t, 100 + t)
        if i == 20:
            assert all(
                o.reason
                for o in area.context(t, pose.positions[0], pose.orientations[0], None).offers
            )
    ctx = area.context(1.1, pose.positions[0], pose.orientations[0], None)
    assert ctx.current and ctx.current.state == "cancelled"
    assert ctx.possession and ctx.possession.state == "released"
    if event == "detached":
        assert ctx.state == "ready"
        return
    assert ctx.state == "interrupted"
    if event != "pad":
        assert all(o.reason for o in ctx.offers)
        if event == "blocked":
            assert "blocked by mug" in ctx.detail
        if event == "tilted":
            assert "tilted past 4°" in ctx.detail
        return
    (reset,) = [o for o in ctx.offers if not o.reason]
    assert reset.verb == "recover" and reset.object_name == "Kitchen counter"
    recovery = area.prepare(
        Action(verb="recover", target="tins"), hold, _neutral(), 1.1, 0.25, 1, actual=pose
    )
    assert recovery and all(stage.opening == 1 for stage in recovery.stages)
    release, unload, *returns = recovery.stages
    assert release.name == "release" and unload.name == "unload"
    delta = release.target.positions[LEFT.hand] - hold.positions[4]
    assert -0.012 <= delta[0] < -0.010 and delta[2] == 0
    assert unload.target.positions[0, 2] > release.target.positions[0, 2]
    assert returns[-1].name == "align"
    assert all(stage.target.positions[2, 1] > 1.8 for stage in recovery.stages)


@pytest.mark.parametrize("offset", [-0.009, 0.0, 0.009])
def test_open_left_hand_clears_the_counter_rim_before_drawing_back(offset: float) -> None:
    _, program = _hold(ready(), LEFT)
    program.carried = True
    goal = np.array([-1.28, 2.44, 0.9685])
    hold = _neutral()
    wrist = Rotation.from_euler("xyz", [1, 53, 86], degrees=True)
    hold.orientations[4] = wrist.as_quat(scalar_first=True)
    hold.positions[4] = goal - wrist.apply([0.204, offset, -0.016])
    program.land(hold, _neutral(), goal)
    _phase(program, "release")
    wrists = KeypointPoses(hold.positions[4:6].copy(), hold.orientations[4:6])
    sample = ObjectObservation(1, tuple(goal), (0, 0), 1.86, 0.0006, robot_force=0.0)
    update = program.step(1, wrists, settled=True, observation=sample)
    assert update
    if offset:
        # Zero force does not mean the rim is centred under the open jaws.
        assert program.phase == "release" and update.correction and program.openings == (1, 1)
        shift = update.target.positions[0] - hold.positions[4]
        np.testing.assert_allclose(shift[:2], wrist.apply([0, offset, 0])[:2], atol=1e-8)
        assert shift[2] == 0
        wrists.positions[0] += shift
        sample = replace(sample, time=2.4)
        update = program.step(2.4, wrists, settled=True, observation=sample)
    assert update and program.phase == "retract" and program.openings == (1, 1)
    np.testing.assert_allclose(update.target.positions[0, :2], wrists.positions[0, :2])
    assert update.target.positions[0, 2] - wrists.positions[0, 2] > 0.112


@pytest.mark.parametrize(
    ("gap", "across", "forward", "pullback"),
    [
        (0.0417, -0.0042, -0.0037, 0.007),
        (0.0213, -0.0073, 0.0115, 0.007),
        # 52d6 drifted right and forward together before landing 28 mm deep.
        (0.0379, 0.0051, 0.0070, 0.0121),
        (0.0159, 0.0104, 0.0207, 0.014),
        (0.006, 0.0104, 0.0207, 0.0),
    ],
)
def test_deep_left_landing_slows_over_the_patch_until_supported(
    gap: float, across: float, forward: float, pullback: float
) -> None:
    run, transfer = _hold(ready(), LEFT)
    assert run.observation
    transfer.carried = True
    goal = np.asarray([-1.44, 2.42, 0.9685])
    neutral = _neutral()
    transfer.land(neutral, neutral, goal)
    _phase(transfer, "place")
    # At this approach the tin reached the marker over 40 mm above
    # the counter. The original descent went through a 13.6 N impact.
    sample = replace(
        run.observation,
        time=0.56,
        object_position=tuple(goal + np.array([across, forward, gap])),
        support_force=0,
        clearance=gap,
    )
    wrists = KeypointPoses(neutral.positions[4:6], neutral.orientations[4:6])
    correction = transfer.step(0.56, wrists, settled=True, observation=sample)
    assert correction and correction.correction
    dx, dy, dz = correction.target.positions[LEFT.hand]
    assert -min(0.014, gap) <= dz < 0
    assert dy == pytest.approx(-pullback)
    if gap > 0.008:
        assert 0 < dx <= 0.009
    else:
        assert dx == 0
    assert transfer.phase == "place" and transfer.openings[LEFT.hand] < 1
    np.testing.assert_array_equal(transfer.destination, goal)


@pytest.mark.parametrize("tin", [LEFT, RIGHT])
@pytest.mark.parametrize("settles", [True, False])
def test_last_step_allows_wrist_to_settle_before_testing_the_rim(tin: Tin, settles: bool) -> None:
    area = ready()
    _, program = _lift(area, tin)
    _phase(program, "reach")
    sample = area.latest[tin.name].observation
    wrists = KeypointPoses(np.zeros((2, 3)), np.tile([1.0, 0, 0, 0], (2, 1)))
    centred = np.asarray(program.pickup) - [0.158, 0, 0]
    wrists.positions[tin.hand] = centred + np.array([0.041, 0, 0.13])
    assert program.step(0.5, wrists, settled=False, observation=sample) is None
    assert program.phase == "reach" and program.openings == (1, 1)

    if settles:
        wrists.positions[tin.hand] = centred + np.array([0.0, 0, 0.13])
        lower = program.step(0.56, wrists, settled=True, observation=replace(sample, time=0.56))
        assert lower and not lower.correction and program.phase == "lower"
    else:
        # Even with continuing motion, the approach must finish or fail.
        for now in (0.56, 0.62, 0.68, 0.72):
            assert (
                program.step(now, wrists, settled=False, observation=replace(sample, time=now))
                is None
            )
        with pytest.raises(ValueError, match="entry band"):
            program.step(0.76, wrists, settled=False, observation=replace(sample, time=0.76))
        assert program.phase == "reach" and program.openings == (1, 1)


@pytest.mark.parametrize("tin", [LEFT, RIGHT])
@pytest.mark.parametrize(
    "event",
    [
        "side",
        "outside",
        "inside",
        "short",
        "deep",
        "far",
        "miss",
        "contact",
        "missing",
        "loose",
        "moved",
        "low",
    ],
)
def test_second_pick_rechecks_the_rim_from_planted_feet(tin: Tin, event: str) -> None:
    area = ready()
    _, program = _lift(area, tin)
    _phase(program, "reach")
    target = program.stages[program.index].target
    before = target.positions.copy()
    neutral = _neutral()
    wrists = KeypointPoses(neutral.positions[4:6].copy(), neutral.orientations[4:6].copy())
    hand = tin.hand
    reading = replace(
        area.latest[tin.name].observation,
        time=0.5,
        robot_force=None if event == "missing" else (0.25 if event == "contact" else 0.0),
        support_force=0.2 if event == "loose" else 1.8,
    )
    if event == "moved":
        x, y, z = reading.object_position
        reading = replace(reading, object_position=(x + 0.005, y, z))
    wrists.orientations[hand] = [1, 0, 0, 0]
    centred = np.asarray(program.pickup) - np.array([0.158, 0, 0])
    # On opposite approaches in a896 the open left wrist missed the
    # centre by +19 and -30 mm. Both stops preceded finger contact.
    error = {
        # In d9ef the right pad overshot in depth by 31 and 29 mm.
        "deep": (0.007, -0.031, 0.112),
        "far": (0.007, -0.040, 0.112),
        "short": (0.0, 0.029, 0.133),
        "outside": (0.019, -0.009, 0.138),
        "inside": (-0.030, -0.012, 0.119),
    }.get(event, (-0.034, 0.012, 0.101 if event == "low" else 0.130))
    wrists.positions[hand] = centred + error
    if event not in ("side", "outside", "inside", "short", "deep", "miss"):
        with pytest.raises(ValueError, match="entry band"):
            program.step(0.5, wrists, settled=True, observation=reading)
        assert program.phase == "reach" and program.openings == (1, 1)
        return
    update = program.step(0.5, wrists, settled=True, observation=reading)
    assert update and update.correction and isinstance(update.walk, PlantedFeet)
    assert program.phase == "reach" and program.openings == (1, 1)
    delta = update.target.positions - before
    assert 0 < np.linalg.norm(delta) <= 0.022001
    assert delta[hand, :2] @ error[:2] < 0
    correction = delta[hand, :2].copy()
    delta[hand, :2] = 0
    np.testing.assert_array_equal(delta, 0)
    np.testing.assert_array_equal(target.positions, before)
    now = program.reference_end + 0.45
    reading = replace(reading, time=now)
    if event == "miss":
        with pytest.raises(ValueError, match="entry band"):
            program.step(now, wrists, settled=True, observation=reading)
        assert program.phase == "reach" and program.openings == (1, 1)
        return
    wrists.positions[hand] = centred + np.array([0.006, 0.010, 0.123])
    lower = program.step(now, wrists, settled=True, observation=reading)
    assert lower and program.phase == "lower" and lower.walk is update.walk
    if hand == RIGHT.hand:
        base = program.stages[program.index].target
        np.testing.assert_allclose(
            lower.target.positions[hand, :2] - base.positions[hand, :2], correction
        )


@pytest.mark.parametrize("lands", [True, False])
def test_line_up_checks_the_trailing_ankle_before_offering_the_next_reach(lands: bool) -> None:
    area = ready()
    action = Action(verb="approach", target="tins")
    pose = _neutral()
    pose.positions[:] = AWAY.root
    pose.orientations[:] = QUAT
    program = area.prepare(action, pose, _neutral(), 0.5, 0.25, 1)
    assert program
    run = ProgramExecution(program, "map", 0.50, area.digest)
    area.start(action, run)
    assert run.advance(0.50, pose)
    pose.positions[4:6] = program.stages[-1].target.positions[:2]
    pose.positions[0] = EDGE.root
    # In the kitchen run the right ankle started 53 mm above the floor,
    # then rose to 83 mm as the left arm came up.
    pose.positions[2:4] = [[-1.394, 0.850, 0.053], [-1.181, 0.797, 0.035]]
    updates = 0
    for i in range(1, 551):
        now = 0.5 + 0.02 * i
        for tin in (LEFT, RIGHT):
            area.observe(tin_sample(tin, 100 + now), now, 100 + now)
        area.fresh(now)
        update = run.advance(now, pose)
        if update:
            assert update.correction and isinstance(update.walk, PickupSteps)
            assert program.openings == (1, 1)
            updates += 1
            if lands:
                pose.positions[2:4] = [[-1.43, 0.719, 0.035], [-1.17, 0.719, 0.035]]
            else:
                pose.positions[2, 2] = 0.083
        area.refresh(pose)
        if not run.running:
            break
    assert updates == 1 and area.current
    if lands:
        assert area.current.state == "succeeded"
    else:
        assert area.current.state == "failed"
        assert "feet flat" in area.current.detail
        assert area.state == "ready"


@pytest.mark.parametrize(
    "event", ["clear", "touch_again", "moved", "weak_support", "hard_contact", "pinch", "unknown"]
)
def test_one_finger_brushing_a_stationary_rim_only_allows_a_horizontal_trim(event: str) -> None:
    area = ready()
    _, program = _lift(area, LEFT)
    _phase(program, "reach")
    sample = area.latest[LEFT.name].observation
    wrists = KeypointPoses(np.zeros((2, 3)), np.tile([1.0, 0, 0, 0], (2, 1)))
    wrists.positions[0] = np.add(sample.object_position, (-0.158, 0, 0.12))
    hover = program.step(0.5, wrists, settled=True, observation=sample)
    assert hover

    # Last open hand reading after the return walk at 16 ms motor delay.
    rotation = Rotation.from_euler("xyz", [0.4, 56.6, -87.9], degrees=True)
    wrists.orientations[0] = rotation.as_quat(scalar_first=True)
    wrists.positions[0] = sample.object_position - rotation.apply([0.209, -0.012, -0.027])
    now = program.reference_end + 0.45
    reading = replace(
        sample,
        time=now,
        object_position=tuple(
            np.add(sample.object_position, (0.005 if event == "moved" else 0, 0, 0))
        ),
        robot_force={"hard_contact": 1.5, "unknown": None}.get(event, 0.316),
        support_force=0.3 if event == "weak_support" else 1.875,
        finger_forces=(0.3 if event == "pinch" else 0.0, 0.0),
    )
    if event not in ("clear", "touch_again"):
        with pytest.raises(ValueError, match="above the rim"):
            program.step(now, wrists, settled=True, observation=reading)
        return
    trim = program.step(now, wrists, settled=True, observation=reading)
    assert trim and trim.correction and isinstance(trim.walk, PlantedFeet)
    delta = trim.target.positions - hover.target.positions
    assert 0.011 < np.linalg.norm(delta[0, :2]) <= 0.012
    assert delta[0, 0] < -0.011 and delta[0, 2] == 0
    assert not delta[1:].any()
    assert program.phase == "lower" and program.openings == (1, 1)
    now = program.reference_end + 0.45
    if event == "touch_again":
        with pytest.raises(ValueError, match="above the rim"):
            program.step(now, wrists, settled=True, observation=replace(reading, time=now))
        return
    wrists.positions[0] += delta[0]
    lower = program.step(
        now, wrists, settled=True, observation=replace(reading, time=now, robot_force=0.0)
    )
    assert lower and lower.target.positions[0, 2] < trim.target.positions[0, 2]
    assert program.openings == (1, 1)


@pytest.mark.parametrize("event", ["contact", "moved", "unsupported", "miss"])
def test_open_hand_never_continues_blindly_through_the_rim(event: str) -> None:
    area = ready()
    _, program = _lift(area, RIGHT)
    _phase(program, "reach")
    sample = area.latest[RIGHT.name].observation
    wrists = KeypointPoses(np.zeros((2, 3)), np.tile([1.0, 0, 0, 0], (2, 1)))
    wrists.positions[1] = np.add(sample.object_position, (-0.158, 0, 0.12))
    assert program.step(0.5, wrists, settled=True, observation=sample)
    now = program.reference_end + 0.45
    wrists.positions[1] = np.add(sample.object_position, (-0.184, 0, 0.052))
    if event == "miss":
        wrists.positions[1, 0] += 0.035
    sample = replace(
        sample,
        time=now,
        object_position=tuple(
            np.add(sample.object_position, (0.008 if event == "moved" else 0, 0, 0))
        ),
        robot_force=0.25 if event == "contact" else 0.0,
        support_force=0.0 if event == "unsupported" else 1.86,
    )
    with pytest.raises(ValueError, match="above the rim"):
        program.step(now, wrists, settled=True, observation=sample)
    assert program.openings == (1, 1) and program.phase == "lower"


@pytest.mark.parametrize("offset, drop", [(0.019, 0.0), (0.008, 0.025)])
def test_loaded_table_descent_centres_in_air_before_taking_the_next_step(
    offset: float, drop: float
) -> None:
    area = ready()
    run, transfer = _hold(area, LEFT)
    assert run.observation
    goal = np.asarray([-1.0, 0.16, 0.777])
    transfer.carried = True
    transfer.land(_neutral(), _neutral(), goal)
    area.start(Action(verb="place", target="tin_2/here/-50/8"), run)
    _phase(transfer, "place")
    sample = replace(
        run.observation,
        time=0.56,
        support_force=0,
        clearance=0.055,
        object_position=tuple(goal + np.array([-offset, 0, 0.055])),
        object_orientation=(1.0, 0.0, 0.0, 0.0),
    )
    wrists = KeypointPoses(np.zeros((2, 3)), np.tile([1.0, 0, 0, 0], (2, 1)))
    descent = transfer.step(0.56, wrists, settled=True, observation=sample)
    assert descent and descent.correction and transfer.phase == "place"
    assert 0 < descent.target.positions[0, 0] <= 0.014
    assert descent.target.positions[0, 2] == pytest.approx(-drop)
    assert transfer.openings[0] < 1


@pytest.mark.parametrize("tin", [LEFT, RIGHT])
def test_counter_withdrawal_clears_the_lip_before_lowering_the_hands(tin: Tin) -> None:
    _, transfer = _hold(ready(), tin)
    transfer.carried = True
    pose = _neutral()
    heading = Rotation.from_euler("z", 90, degrees=True)
    pose.positions[:] = [-1.28, 1.98, 0.79]
    pose.orientations[:] = heading.as_quat(scalar_first=True)
    pose.positions[4 + tin.hand, 2] = 1.14
    landing = np.array([-1.18, 2.44, 0.9685])
    station = transfer.land(pose, _neutral(), landing)
    retreat, rest = transfer.stages[-2:]
    assert (retreat.name, rest.name) == ("return", "align")
    # At 1.98 m the open right finger caught the counter during "align".
    assert 1.80 < station.root[1] < 1.88
    assert retreat.target.positions[tin.hand, 2] > 1.30
    assert retreat.target.positions[2, 1] == pytest.approx(station.root[1])
    np.testing.assert_array_equal(rest.target.positions[2], station.root)
    np.testing.assert_array_equal(transfer.destination, landing)


def test_landing_arc_follows_the_hand_and_grasp_at_the_high_surface() -> None:
    right = replace(LEFT, hand=RIGHT.hand)
    np.testing.assert_allclose(right.landing_offset(0.9685), (0, 0.024))
    np.testing.assert_array_equal(right.landing_offset(0.946, sideways=True), (0, 0))
    np.testing.assert_array_equal(right.landing_offset(0.776), (0, 0))


@pytest.mark.parametrize("tin", [LEFT, RIGHT])
def test_loaded_turn_folds_about_the_pinched_tin_and_recovers_reach(tin: Tin) -> None:
    area = ready()
    _, program = _hold(area, tin)
    program.carried = True
    reading = area.fresh(0.52)
    hand = 4 + tin.hand
    neutral = _neutral()
    neutral.orientations[hand] = Rotation.from_euler("y", 52, degrees=True).as_quat(
        scalar_first=True
    )
    anchor = GlobalReference(neutral, EDGE.root, QUAT)
    backward = np.array([-0.2, 0, 0])

    def centre() -> FloatArray:
        wrist = Rotation.from_quat(anchor.local_orientations[hand], scalar_first=True)
        return np.asarray(
            anchor.local_positions[hand] + wrist.apply([0.18, 0.0, -0.015]), dtype=np.float64
        )

    initial = centre()
    before = initial
    for _ in range(60):
        program.drive(anchor, reading, backward, 0.02)
        current = centre()
        # Move the pinched cylinder on one straight line inboard while
        # lifting. Yaw the wrist about the load rather than sweeping it.
        assert np.linalg.norm(current - before) <= 0.14 * 0.02
        progress = (current[2] - initial[2]) / 0.13
        offset = np.array([-0.067, -0.034] if tin is LEFT else [-0.041, 0.0])
        np.testing.assert_allclose(current[:2] - initial[:2], progress * offset, atol=1e-8)
        before = current
    assert before[2] == pytest.approx(initial[2] + 0.13)
    # After backing out and again after going back toward the table,
    # verify the actual grip centre. Only the right forearm needs to turn.
    # The right grip starts climbing toward the counter only beyond
    # the pivot. One tick raises it 2.4 mm, then backing out undoes it.
    for y, dx, dz in ((1.21, 0.029, 0.0), (1.50, 0.029, 0.0024), (0.90, 0.0, 0.0)):
        anchor.position[1] = y
        program.drive(anchor, reading, backward, 0.02)
        offset = np.array([dx, 0, dz]) if tin is RIGHT else np.zeros(3)
        np.testing.assert_allclose(centre(), before + offset, atol=1e-8)
    # Tilt feedback cannot rotate the load out of the selected patch.
    tilted = replace(
        reading,
        observation=replace(
            reading.observation,
            object_orientation=tuple(
                Rotation.from_euler("x", 4, degrees=True).as_quat(scalar_first=True)
            ),
        ),
    )
    for _ in range(12):
        program.drive(anchor, tilted, np.array([0.0, 0.0, 0.25]), 0.02)
    np.testing.assert_allclose(centre(), before, atol=1e-8)
    for y in np.linspace(1.48, 1.95, 190):
        anchor.position[1] = y
        program.drive(anchor, reading, np.array([0.2, 0, 0]), 0.02)
    height = 0.385 if tin is RIGHT else 0.13
    np.testing.assert_allclose(centre(), initial + np.array([0.0, 0.0, height]), atol=1e-8)
    assert program.waiting and program.openings[tin.hand] < 0.67


@pytest.mark.parametrize("event", ["centred", "still_low", "too_far", "touch", "moved"])
def test_open_hand_remeasures_a_low_inboard_reach_before_descent(event: str) -> None:
    area = ready()
    _, program = _lift(area, LEFT)
    neutral = _neutral()
    wrists = KeypointPoses(neutral.positions[4:6].copy(), neutral.orientations[4:6].copy())
    sample = area.latest[LEFT.name].observation
    _phase(program, "raise")
    reach = program.step(0.5, wrists, settled=True, observation=sample)
    assert reach and program.phase == "reach"
    now = program.reference_end + 0.44
    centre = np.asarray(sample.object_position) - [0.158, 0, 0]
    wrists.orientations[0] = [1, 0, 0, 0]
    wrists.positions[0] = centre + np.array([-0.037, -0.020, 0.106])
    sample = replace(sample, time=now)
    if event == "touch":
        sample = replace(sample, robot_force=0.25)
    if event == "moved":
        sample = replace(sample, object_position=(LEFT.x + 0.006, *sample.object_position[1:]))
    if event == "too_far":
        wrists.positions[0, 0] -= 0.007
    if event in ("touch", "moved", "too_far"):
        with pytest.raises(ValueError, match="entry band"):
            program.step(now, wrists, settled=True, observation=sample)
        assert program.phase == "reach" and program.openings == (1, 1)
        return
    raised = program.step(now, wrists, settled=True, observation=sample)
    assert raised and raised.correction and isinstance(raised.walk, PlantedFeet)
    delta = raised.target.positions - reach.target.positions
    np.testing.assert_allclose(delta, np.array([[0, 0, 0.016], [0, 0, 0], [0, 0, 0]]), atol=1e-8)
    now = program.reference_end + 0.44
    sample = replace(sample, time=now)
    if event == "still_low":
        with pytest.raises(ValueError, match="entry band"):
            program.step(now, wrists, settled=True, observation=sample)
        assert program.openings == (1, 1)
        return
    wrists.positions[0] = centre + np.array([0.008, -0.021, 0.123])
    lower = program.step(now, wrists, settled=True, observation=sample)
    assert lower and lower.walk is raised.walk and program.phase == "lower"
    np.testing.assert_allclose(program.entry_shift, [0, 0.012])
    assert program.openings == (1, 1)


def test_loaded_right_pick_uses_the_pad_margin_before_closing() -> None:
    area = ready()
    _, program = _lift(area, RIGHT)
    _phase(program, "lower")
    sample = area.latest[RIGHT.name].observation
    wrists = KeypointPoses(np.zeros((2, 3)), np.tile([1.0, 0, 0, 0], (2, 1)))
    rotation = Rotation.from_euler("ZY", [-90, 49], degrees=True)
    wrists.orientations[1] = rotation.as_quat(scalar_first=True)
    # This centred entry held at first. With 16 ms delay, a turn took the
    # axis from 163 to 186 mm and the final steps took it past the tips.
    wrists.positions[1] = sample.object_position - rotation.apply([0.184, -0.001, -0.018])
    trim = program.step(0.5, wrists, settled=True, observation=sample)
    assert trim and trim.correction and program.openings == (1, 1)
    delta = trim.target.positions - program.stages[program.index].target.positions
    assert -0.010 < delta[1, 1] < -0.006
    # Do not keep nudging an otherwise valid grasp if the arm under-tracks.
    now = program.reference_end + 0.45
    close = program.step(now, wrists, settled=True, observation=replace(sample, time=now))
    assert close and not close.correction and program.phase == "close"


@pytest.mark.parametrize("event", ["settled", "miss", "contact"])
def test_open_left_hand_waits_above_the_rim_after_crossing_the_centre(event: str) -> None:
    area = ready()
    _, program = _lift(area, LEFT)
    _phase(program, "reach")
    sample = area.latest[LEFT.name].observation
    wrists = KeypointPoses(np.zeros((2, 3)), np.tile([1.0, 0, 0, 0], (2, 1)))
    centre = np.asarray(sample.object_position) - [0.158, 0, 0]
    # The left grip swung from 27 mm inboard to 20 mm outboard while
    # standing still. The open jaws have only 12 mm of margin either side.
    wrists.positions[0] = np.add(centre, [-0.027, -0.008, 0.116])
    first = program.step(0.52, wrists, settled=True, observation=replace(sample, time=0.52))
    assert first and first.correction and program.phase == "reach"
    now = program.reference_end + 0.44
    wrists.positions[0] = np.add(centre, [0.020, -0.013, 0.108])
    if event == "contact":
        with pytest.raises(ValueError, match="entry band"):
            program.step(
                now, wrists, settled=True, observation=replace(sample, time=now, robot_force=0.52)
            )
        return
    second = program.step(now, wrists, settled=True, observation=replace(sample, time=now))
    assert second and second.correction and second.walk is first.walk
    delta = second.target.positions - program.stages[program.index].target.positions
    np.testing.assert_allclose(delta[0], [-0.012, 0, 0], atol=1e-8)
    assert program.phase == "reach" and program.openings == (1, 1)
    now = program.reference_end + 0.44
    if event == "miss":
        with pytest.raises(ValueError, match="entry band"):
            program.step(now, wrists, settled=True, observation=replace(sample, time=now))
        return
    wrists.positions[0] = np.add(centre, [0.001, -0.016, 0.102])
    lower = program.step(now, wrists, settled=True, observation=replace(sample, time=now))
    assert lower and program.phase == "lower" and program.openings == (1, 1)
