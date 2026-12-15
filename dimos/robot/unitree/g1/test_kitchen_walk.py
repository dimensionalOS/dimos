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

"""Exercise the same scene offers, receipts and observed walk used by a routine."""

from dataclasses import replace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.control.holosoma.models import MODEL_DIR
from dimos.control.holosoma.reference import GlobalReference
from dimos.orchestration.action_routine import Routine
from dimos.robot.unitree.g1.kitchen_actions import KitchenActions
from dimos.robot.unitree.g1.kitchen_walk import AisleWalk, WalkPhase
from dimos.robot.unitree.g1.kitchen_workspace import AISLE_TURN_Y, Station, TaskFrame
from dimos.robot.unitree.g1.test_tin_actions import QUAT, _hold, _neutral, _start, ready, tin_sample
from dimos.robot.unitree.g1.test_tote_actions import far_tote, scene
from dimos.robot.unitree.g1.tin_program import EDGE, LEFT, RIGHT, Tin
from dimos.simulation.scenes.kitchen_living.observations import KitchenFrame, NearbyBody
from dimos.spec.actions import Action

NORTH = Rotation.from_euler("z", np.pi / 2).as_quat(scalar_first=True)
COUNTER_STANCE = Station(np.array([-1.30, 1.94, 0.77]), np.pi / 2, True)
VISIT = Action(verb="approach", target=RIGHT.name)
OUTBOUND = Action(verb="navigate", target="tin_1/counter")
PLACE = Action(verb="place", target=OUTBOUND.target)


def _frame(stamp: float) -> KitchenFrame:
    first = tin_sample(RIGHT, stamp)
    tote = scene(stamp).model_copy(update={"main_pose": first.main_pose})
    return KitchenFrame(objects=(tote, far_tote(tote), first, tin_sample(LEFT, stamp)))


@pytest.fixture
def kitchen() -> KitchenActions:
    kitchen = KitchenActions(None, MODEL_DIR)
    for i in range(26):
        t = i * 0.02
        kitchen.observe_frame(_frame(100 + t), t, 100 + t, EDGE.root)
    return kitchen


def _clear_table(collection: str = "tins_on_table") -> Routine:
    return Routine(
        name="Clear table",
        version=2,
        for_each=collection,
        steps=(
            Action(verb="approach", target="item"),
            Action(verb="pick", target="item"),
            Action(verb="navigate", target="counter"),
            Action(verb="place", target="counter"),
        ),
    )


def test_surface_role_keeps_the_visit_and_crossing_in_the_review(kitchen: KitchenActions) -> None:
    context = kitchen.context(0.5, EDGE.root, QUAT, None)
    recipe = _clear_table("tins_in_strip")
    concrete = recipe.expand(context)
    assert concrete.steps == (
        VISIT,
        Action(verb="pick", target="tin_1"),
        OUTBOUND,
        PLACE,
        Action(verb="approach", target="tin_2"),
        Action(verb="pick", target="tin_2"),
        Action(verb="navigate", target="tin_2/counter"),
        Action(verb="place", target="tin_2/counter"),
    )
    concrete.compile(context)
    with pytest.raises(ValueError, match="requires"):
        recipe.model_copy(update={"steps": recipe.steps[1:]}).expand(context)
    with pytest.raises(ValueError, match="requires"):
        recipe.model_copy(update={"steps": (*recipe.steps[:2], recipe.steps[-1])}).expand(context)
    with pytest.raises(ValueError, match="Pick up"):
        context.resolve(OUTBOUND, context.revision)
    assert context.resolve(VISIT, context.revision).produces == "ready"


def test_table_collection_includes_a_settled_tin_outside_the_slide_strip(
    kitchen: KitchenActions,
) -> None:
    for i in range(26, 54):
        t = i * 0.02
        frame = _frame(100 + t)
        moved = tin_sample(RIGHT, 100 + t, position=(RIGHT.x, 0.195, 0.777))
        kitchen.observe_frame(
            KitchenFrame(objects=(*frame.objects[:2], moved, frame.objects[-1])),
            t,
            100 + t,
            EDGE.root,
        )
    context = kitchen.context(1.06, EDGE.root, QUAT, None)
    first, second = context.objects[:2]
    assert first.collections == ("tins_on_table",)
    assert second.collections == ("tins_on_table", "tins_in_strip")
    assert first.destinations == {"counter": OUTBOUND.target}
    assert second.destinations["outward"] == "tin_2_out"
    assert context.resolve(VISIT, context.revision).produces == "ready"
    recipe = _clear_table()
    assert len(recipe.expand(context).steps) == 8
    strip = recipe.model_copy(update={"for_each": "tins_in_strip"})
    assert [step.target for step in strip.expand(context).steps] == [
        "tin_2",
        "tin_2",
        "tin_2/counter",
        "tin_2/counter",
    ]
    assert not kitchen.context(1.50, EDGE.root, QUAT, None).objects


@pytest.mark.parametrize(
    ("position", "collection_size"),
    [
        ((RIGHT.x, 0.02, 0.777), 2),  # On the table but too deep to grasp.
        ((RIGHT.x, 2.44, 0.969), 1),  # Already delivered.
        ((RIGHT.x, 0.17, 0.056), 1),  # Same XY, now on the floor.
    ],
)
def test_table_membership_requires_the_support_and_never_omits_a_blocked_member(
    kitchen: KitchenActions, position: tuple[float, float, float], collection_size: int
) -> None:
    for i in range(26, 54):
        t = i * 0.02
        frame = _frame(100 + t)
        moved = tin_sample(RIGHT, 100 + t, position=position)
        kitchen.observe_frame(
            KitchenFrame(objects=(*frame.objects[:2], moved, frame.objects[-1])),
            t,
            100 + t,
            EDGE.root,
        )
    context = kitchen.context(1.06, EDGE.root, QUAT, None)
    matched = [o.target for o in context.objects if "tins_on_table" in o.collections]
    if collection_size == 1:
        assert matched == [LEFT.name]
        assert len(_clear_table().expand(context).steps) == 4
    else:
        assert matched == [RIGHT.name, LEFT.name]
        pick = next(o for o in context.offers if o.verb == "pick" and o.target == RIGHT.name)
        assert pick.reason and "deep" in pick.reason
        with pytest.raises(ValueError, match="unavailable for tin_1"):
            _clear_table().expand(context)


@pytest.mark.parametrize(("gap", "speed"), [(0.12, 0.20), (0.038, 0.10), (0.011, 0.037), (0, 0)])
def test_return_brakes_before_the_next_pickup(
    kitchen: KitchenActions, gap: float, speed: float
) -> None:
    context = kitchen.context(0.5, COUNTER_STANCE.root, NORTH, None)
    context.resolve(VISIT, context.revision)
    actual = _neutral()
    actual.positions[0] = COUNTER_STANCE.root
    actual.orientations[0] = NORTH
    plan = kitchen.prepare(VISIT, actual, actual, _neutral(), 0.50, 0.2, 0.5)
    assert isinstance(plan, AisleWalk)
    plan.phase = WalkPhase.WALK
    at = plan.goal.root + np.array([0, gap, 0])
    reference = GlobalReference(_neutral(), at, QUAT)
    velocity = plan.advance(0.54, reference, kitchen.tins.fresh(0.54), at, QUAT)
    assert velocity is not None
    np.testing.assert_allclose(velocity, [speed, 0, 0], atol=1e-8)
    assert plan.phase is (WalkPhase.ARRIVE if gap == 0 else WalkPhase.WALK)


def test_empty_return_cannot_reopen_the_previous_result_when_the_feet_stop() -> None:
    area = ready()
    previous = _start(area)
    previous.state = "completed"
    assert area.current
    area.current = area.current.model_copy(update={"state": "succeeded"})
    receipt = area.start_walk(VISIT, AisleWalk(EDGE, 0.6))
    # Switching from the walk to the line-up stops the old reference.
    # No final pose is supplied for the already completed manipulation.
    area.refresh()
    assert area.current == receipt and receipt.state == "running"
    assert area.state == "ready" and area.execution is None


def test_visit_in_reach_is_an_immediate_receipt_without_steps(kitchen: KitchenActions) -> None:
    ctx = kitchen.context(0.5, EDGE.root, QUAT, None)
    ctx.resolve(VISIT, ctx.revision)
    actual = _neutral()
    actual.positions[0] = EDGE.root
    actual.orientations[0] = QUAT
    plan = kitchen.prepare(VISIT, actual, actual, _neutral(), 0.50, 0.2, 0.5)
    assert isinstance(plan, AisleWalk)
    receipt = kitchen.start(VISIT, plan)
    after = kitchen.context(0.5, EDGE.root, QUAT, None)
    assert receipt.state == "succeeded" and after.current == receipt
    assert kitchen.tins.walk is None and kitchen.unloaded and kitchen.tins.execution is None
    assert after.resolve(Action(verb="pick", target=RIGHT.name), after.revision).via == VISIT


def test_frame_rounding_cannot_erase_the_next_visit_but_real_skew_does(
    kitchen: KitchenActions,
) -> None:
    # Both stamps express 6104 ticks from the same clock, converted from
    # seconds and nanoseconds respectively.
    wall = 10 + 6104 * 0.02
    kitchen.observe_frame(_frame(132.08), 0.52, wall, EDGE.root)
    assert len(kitchen.context(0.52, EDGE.root, QUAT, None).objects) == 4
    kitchen.observe_frame(_frame(132.11), 0.54, wall + 0.02, EDGE.root)
    assert not kitchen.aisle_observed(0.54)
    assert not kitchen.context(0.54, EDGE.root, QUAT, None).objects


def test_walk_uses_actual_arrival_and_rotated_spawn_at_both_edges() -> None:
    sample = ready().fresh(0.5)
    frame = TaskFrame(np.array([1.3, -1.7, 0.0]), Rotation.from_euler("z", 1.3))
    sample = replace(sample, frame=frame)
    for goal, origin in ((COUNTER_STANCE, EDGE), (EDGE, COUNTER_STANCE)):
        direction = Rotation.from_euler("z", origin.heading)
        walk = AisleWalk(goal, 0.5)
        reference = GlobalReference(
            _neutral(),
            frame.rotation.inv().apply(origin.root - frame.origin),
            (frame.rotation.inv() * direction).as_quat(scalar_first=True),
        )
        phases = set()
        for i in range(2000):
            velocity = walk.advance(
                0.5 + i * 0.02,
                reference,
                sample,
                reference.position,
                reference.rotation.as_quat(scalar_first=True),
            )
            phases.add(walk.phase)
            if velocity is None:
                break
            assert np.linalg.norm(velocity[:2]) <= 0.21 and abs(velocity[2]) <= 0.25
            reference.advance(velocity, 0.02)
        assert phases == set(WalkPhase) - {WalkPhase.ALIGNED}
        assert velocity is None
        measured = frame.rotation.apply(reference.position) + frame.origin
        np.testing.assert_allclose(measured, goal.root, atol=0.006)
        assert (
            abs(goal.turn((frame.rotation * reference.rotation).as_quat(scalar_first=True))) < 0.006
        )


def test_walk_refuses_moved_obstacles_tracking_error_and_stalls() -> None:
    sample = ready().fresh(0.5)
    walk = AisleWalk(COUNTER_STANCE, 0.5)
    reference = GlobalReference(_neutral(), EDGE.root, QUAT)
    assert walk.departure(sample, EDGE.root, QUAT) is None
    assert walk.departure(sample, EDGE.root, NORTH)
    obstacle = NearbyBody(name="fallen_tote", position=(-1.18, 1.65, 0.10), radius_m=0.24)
    with pytest.raises(ValueError, match="fallen tote"):
        walk.advance(0.52, reference, replace(sample, neighbors=(obstacle,)), EDGE.root, QUAT)
    with pytest.raises(ValueError, match="surrounding"):
        walk.advance(0.52, reference, replace(sample, neighbors=None), EDGE.root, QUAT)
    with pytest.raises(ValueError, match="fell behind"):
        walk.advance(0.52, reference, sample, EDGE.root + np.array([0, 0.20, 0]), QUAT)
    with pytest.raises(ValueError, match="timed out"):
        walk.advance(43.0, reference, sample, EDGE.root, QUAT)


def test_drive_interrupts_the_walk_and_requires_release_preserving_the_lift(
    kitchen: KitchenActions,
) -> None:
    area = kitchen.tins
    execution, load = _hold(area, RIGHT)
    pickup = area.current
    assert pickup and kitchen.begin_walk()
    receipt = kitchen.start(OUTBOUND, AisleWalk(COUNTER_STANCE, 0.52))
    area.refresh()
    assert area.current == receipt and area.possession and area.possession.pickup == pickup
    assert kitchen.check_drive(True, 0.54, 0.10)
    assert not area.walk and area.current and area.current.state == "cancelled"
    assert area.current.id == receipt.id and area.possession.pickup == pickup
    assert execution.running and kitchen.carry is load and load.waiting
    assert kitchen.check_drive(True, 0.56, 0.10)
    assert kitchen.check_drive(False, 0.58, 0.10) is None
    assert kitchen.check_drive(True, 0.60, 0.10) is None


def _holding_frame(t: float, point: tuple[float, float, float]) -> KitchenFrame:
    contacts = tin_sample(RIGHT, 100 + t, hand="right", position=point, pinch=True, support=0)
    return KitchenFrame(objects=(*_frame(100 + t).objects[:2], contacts, tin_sample(LEFT, 100 + t)))


def test_crossing_proves_arrival_before_accepting_a_surface_and_keeps_the_patch(
    kitchen: KitchenActions,
) -> None:
    area = kitchen.tins
    execution, held = _hold(area, RIGHT)
    original = area.current
    assert original
    kitchen.observe_frame(_holding_frame(0.54, (RIGHT.x, 0.17, 0.84)), 0.54, 100.54, EDGE.root)
    ctx = kitchen.context(0.54, EDGE.root, QUAT, None)
    outbound = ctx.resolve(OUTBOUND, ctx.revision)
    assert outbound.produces == "holding_tin_1_at_counter"
    with pytest.raises(ValueError, match="Walk to the counter"):
        ctx.resolve(PLACE, ctx.revision)
    actual = _neutral()
    actual.positions[0] = EDGE.root
    actual.orientations[0] = QUAT
    plan = kitchen.prepare(OUTBOUND, actual, actual, _neutral(), 0.54, 0.2, 0.4)
    assert isinstance(plan, AisleWalk) and kitchen.begin_walk()
    receipt = kitchen.start(OUTBOUND, plan)
    assert receipt.state == "running" and area.current == receipt
    assert area.possession and area.possession.pickup == original
    assert kitchen.drive_reason
    # In a final stance, a fresh landing check must persist. No approach
    # or explicit release can run concurrently with the walk.
    plan.phase = WalkPhase.ARRIVE
    plan.since = 0.01
    root = plan.goal.root
    anchor = GlobalReference(_neutral(), root, NORTH)
    for i in range(17):
        t = 0.56 + 0.02 * i
        kitchen.observe_frame(_holding_frame(t, (-1.20, 2.38, 1.05)), t, 100 + t, root)
        out = area.walk_command(t, anchor, root, NORTH)
        np.testing.assert_array_equal(out, np.zeros(3))
        if not area.walk:
            break
        assert kitchen.context(t, root, NORTH, None).current == receipt
    arrived = kitchen.context(t, root, NORTH, None)
    assert t >= 0.80 and arrived.current and arrived.current.state == "succeeded"
    assert (
        arrived.current.id == receipt.id
        and arrived.possession
        and arrived.possession.pickup == original
    )
    patch = arrived.resolve(PLACE, arrived.revision)
    assert patch.position == pytest.approx((-1.20, 2.40, 0.9685))
    assert held.waiting and execution.running
    t += 0.02
    kitchen.observe_frame(_holding_frame(t, (-1.14, 2.38, 1.05)), t, 100 + t, root)
    with pytest.raises(ValueError, match="confirmed"):
        kitchen.context(t, root, NORTH, None).resolve(PLACE, arrived.revision)
    with pytest.raises(ValueError, match="confirmed"):
        kitchen.prepare(PLACE, actual, actual, _neutral(), t, 0.2, 0.4)
    assert held.waiting
    kitchen.drive(anchor, np.array([-0.10, 0.0, 0.0]), 0.02)
    moved = kitchen.context(t, root, NORTH, None)
    assert moved.revision != arrived.revision
    assert any(not item.reason and "/here/" in item.target for item in moved.offers)


def test_navigation_refuses_an_incomplete_frame_without_falling_back_to_line_up(
    kitchen: KitchenActions,
) -> None:
    _hold(kitchen.tins, RIGHT)
    full = _holding_frame(0.54, (RIGHT.x, 0.17, 0.84))
    kitchen.observe_frame(full, 0.54, 100.54, EDGE.root)
    offered = kitchen.context(0.54, EDGE.root, QUAT, None)
    offered.resolve(OUTBOUND, offered.revision)
    partial = KitchenFrame(objects=_holding_frame(0.56, (RIGHT.x, 0.17, 0.84)).objects[2:])
    kitchen.observe_frame(partial, 0.56, 100.56, EDGE.root)
    actual = _neutral()
    with pytest.raises(ValueError, match="complete, fresh view"):
        kitchen.prepare(OUTBOUND, actual, actual, actual, 0.56, 0.2, 0.4)
    assert not kitchen.tins.walk and kitchen.carry and kitchen.carry.waiting


@pytest.mark.parametrize("event", ["before", "during"])
def test_verify_the_expected_hand_lane_before_crossing_and_during_travel(
    kitchen: KitchenActions,
    event: str,
) -> None:
    _hold(kitchen.tins, RIGHT)
    actual = _neutral()
    actual.positions[0] = EDGE.root
    actual.orientations[0] = QUAT
    position = (RIGHT.x, 0.17, 0.84)
    kitchen.observe_frame(_holding_frame(0.54, position), 0.54, 100.54, EDGE.root)
    if event == "during":
        plan = kitchen.prepare(OUTBOUND, actual, actual, _neutral(), 0.54, 0.2, 0.4)
        assert isinstance(plan, AisleWalk) and kitchen.begin_walk()
        kitchen.start(OUTBOUND, plan)
    obstacle = NearbyBody(name="mug", position=(-1.19, 2.39, 0.96), radius_m=0.055)
    a, b, right, left = _holding_frame(0.56, position).objects
    frame = KitchenFrame(objects=(a, b, right.model_copy(update={"neighbors": (obstacle,)}), left))
    kitchen.observe_frame(frame, 0.56, 100.56, EDGE.root)
    if event == "before":
        ctx = kitchen.context(0.56, EDGE.root, QUAT, None)
        with pytest.raises(ValueError, match="mug"):
            ctx.resolve(OUTBOUND, ctx.revision)
        with pytest.raises(ValueError, match="mug"):
            kitchen.prepare(OUTBOUND, actual, actual, actual, 0.56, 0.2, 0.4)
        return
    with pytest.raises(ValueError, match="mug"):
        kitchen.tins.walk_command(
            0.56, GlobalReference(_neutral(), EDGE.root, QUAT), EDGE.root, QUAT
        )


def test_right_forearm_stays_low_until_the_feet_leave_the_turn() -> None:
    area = ready()
    _, program = _hold(area, RIGHT)
    program.carried = True
    pose = _neutral()
    pivot = np.array([-1.30, AISLE_TURN_Y, 0.77])
    anchor = GlobalReference(pose, pivot, NORTH)
    sample = area.fresh(0.52)
    # The tin sweeps north of the feet when facing the counter.
    ahead = replace(sample.observation, object_position=(-1.20, 1.63, 0.91))
    sample = replace(sample, observation=ahead)
    wrist = 4 + RIGHT.hand
    for _ in range(160):
        drive = program.drive(anchor, sample, np.array([0.0, 0.0, 0.25]), 0.02)
        assert drive[2] == pytest.approx(0.25)
    assert anchor.local_positions[wrist, 2] == pytest.approx(0.13)
    # Forward progress unfolds and raises the load over the high lip.
    for _ in range(235):
        prior = anchor.local_positions[wrist, 2]
        drive = program.drive(anchor, sample, np.array([0.2, 0.0, 0.0]), 0.02)
        assert 0.0 <= anchor.local_positions[wrist, 2] - prior < 0.0025
        anchor.advance(drive, 0.02)
    assert anchor.local_positions[wrist, 2] == pytest.approx(0.385)


@pytest.mark.parametrize(("gap", "speed"), [(0.18, 0.14), (0.072, 0.10), (0.02, 0.05), (0, 0)])
def test_loaded_aisle_walk_brakes_into_turn(gap: float, speed: float) -> None:
    walk = AisleWalk(COUNTER_STANCE, 0.5)
    position = EDGE.root.copy()
    position[1] = AISLE_TURN_Y - gap
    reference = GlobalReference(_neutral(), position, QUAT)
    velocity = walk.advance(0.54, reference, ready().fresh(0.54), position, QUAT)
    assert velocity is not None
    np.testing.assert_allclose(velocity, [-speed, 0, 0], atol=1e-8)
    assert walk.phase is (WalkPhase.STOP if gap == 0 else WalkPhase.BACK)


@pytest.mark.parametrize("tin", [LEFT, RIGHT])
@pytest.mark.parametrize(
    ("gap", "left", "right"),
    [(0.23, 0.14, 0.14), (0.078, 0.0624, 0.10), (0.02, 0.037, 0.037), (0, 0, 0)],
)
def test_loaded_carry_brakes_before_the_lip(
    tin: Tin, gap: float, left: float, right: float
) -> None:
    area = ready()
    _hold(area, tin)
    speed = left if tin is LEFT else right
    actual = _neutral()
    actual.positions[0] = EDGE.root
    actual.orientations[0] = QUAT
    action = Action(verb="navigate", target=f"{tin.name}/counter")
    walk = area.plan_walk(action, actual, 0.52)
    assert walk
    walk.phase = WalkPhase.WALK
    at = walk.goal.root - np.array([0, gap, 0])
    reference = GlobalReference(_neutral(), at, NORTH)
    velocity = walk.advance(0.54, reference, area.fresh(0.54), at, NORTH)
    assert velocity is not None
    np.testing.assert_allclose(velocity, [speed, 0, 0], atol=1e-8)
    assert walk.phase is (WalkPhase.ARRIVE if gap == 0 else WalkPhase.WALK)


@pytest.mark.parametrize("tin", [LEFT, RIGHT])
def test_walking_releases_the_extra_reach_of_a_second_pickup(tin: Tin) -> None:
    # On a return trip the hand reached 23 mm farther forward relative to
    # the torso before clearing the table. The turn then carried that
    # extra extension all the way to the counter and lost the second tin.
    def carry(reach: float) -> float:
        area = ready()
        _, held = _hold(area, tin)
        held.carried = True
        start = _neutral()
        hand = 4 + tin.hand
        start.positions[1, 0] = 0.042
        start.positions[hand, 0] = 0.042 + reach
        anchor = GlobalReference(start, EDGE.root, QUAT)
        moving = np.array([-0.14, 0, 0])
        last = start.positions[hand, 0]
        for _ in range(90):
            held.drive(anchor, area.fresh(0.52), moving, 0.02)
            current = float(anchor.local_positions[hand, 0])
            assert abs(current - last) < 0.003
            last = current
        return float(anchor.local_positions[hand, 0] - anchor.local_positions[1, 0])

    reach = 0.345 if tin is LEFT else 0.302
    assert carry(reach + 0.023) == pytest.approx(carry(reach), abs=0.001)
    # A shorter reach is preserved. The correction stays bounded even on
    # a request far beyond the initial approach envelope.
    assert carry(0.28) - carry(0.26) == pytest.approx(0.02)
    assert carry(0.44) - carry(0.40) == pytest.approx(0.04)


@pytest.mark.parametrize("tin", [LEFT, RIGHT])
def test_counter_approach_selects_room_beside_previous_delivery_then_pins_it(tin: Tin) -> None:
    area = ready()
    _, held = _hold(area, tin)
    source = held.grasp.station.root.copy()
    actual = _neutral()
    actual.positions[0] = EDGE.root
    actual.orientations[0] = QUAT
    action = Action(verb="navigate", target=f"{tin.name}/counter")
    # The last delivery is close enough to obstruct only the nominal lane.
    item = NearbyBody(
        name="delivery", position=(source[0] + tin.direction * 0.04, 2.4, 0.969), radius_m=0.075
    )
    original = area.context(0.52, EDGE.root, QUAT, None, aisle=True)
    original.resolve(action, original.revision)
    sample = replace(area.latest[tin.name], neighbors=(item,))
    area.latest[tin.name] = sample
    ctx = area.context(0.52, EDGE.root, QUAT, None, aisle=True)
    with pytest.raises(ValueError, match="expired"):
        ctx.resolve(action, original.revision)
    offer = ctx.resolve(action, ctx.revision)
    assert ctx.revision == area.context(0.52, EDGE.root, QUAT, None, aisle=True).revision
    walk = area.plan_walk(action, actual, 0.52)
    assert walk and offer.position
    assert walk.goal.root[0] == pytest.approx(offer.position[0])
    shift = source[0] - walk.goal.root[0]
    assert 0.07 < shift * tin.direction <= 0.10
    np.testing.assert_array_equal(held.grasp.station.root, source)
    area.start_walk(action, walk)
    walk.phase = WalkPhase.WALK
    at = walk.goal.root + np.array([shift, -0.5, 0.0])
    velocity = area.walk_command(0.52, GlobalReference(_neutral(), at, NORTH), at, NORTH)
    assert velocity is not None
    assert 0 < velocity[1] * tin.direction <= 0.025
    # Even though the original lane is open now, do not switch in flight.
    moved = item.model_copy(
        update={"position": (walk.goal.root[0] - tin.direction * 0.14, 2.4, 0.969)}
    )
    area.latest[tin.name] = replace(sample, neighbors=(moved,))
    with pytest.raises(ValueError, match="delivery"):
        area.walk_command(0.52, GlobalReference(_neutral(), at, NORTH), at, NORTH)


@pytest.mark.parametrize("offset", [-0.04, 0.0, 0.04])
def test_carried_tin_binds_the_selected_counter_point_before_lowering(
    kitchen: KitchenActions, offset: float
) -> None:
    run, held = _hold(kitchen.tins, RIGHT)
    assert kitchen.begin_walk()
    position = (-1.20, 2.38, 1.05)
    root = COUNTER_STANCE.root
    kitchen.observe_frame(_holding_frame(0.54, position), 0.54, 100.54, root)
    menu = kitchen.context(0.54, root, NORTH, None)
    spots = [o for o in menu.offers if o.verb == "place" and not o.reason]
    assert len(spots) == 3 and spots[0].region
    assert {o.region for o in spots} == {spots[0].region}
    assert [o.position[0] for o in spots if o.position] == pytest.approx([-1.20, -1.16, -1.24])
    spot = next(o for o in spots if o.position and o.position[0] == pytest.approx(-1.20 + offset))
    action = Action(verb="place", target=spot.target)
    assert menu.resolve(action, menu.revision) == spot
    assert held.destination is None and held.waiting
    # Fresh evidence after a little sway must not move this world point.
    kitchen.observe_frame(_holding_frame(0.56, (-1.196, 2.38, 1.05)), 0.56, 100.56, root)
    assert kitchen.tins.prepare(action, _neutral(), _neutral(), 0.56, 0.2, 0.4) is None
    kitchen.start(spot, run)
    assert run.running and not held.waiting and held.openings[RIGHT.hand] < 1
    np.testing.assert_array_equal(held.destination, spot.position)


@pytest.mark.parametrize("event", ["obstacle", "moved", "edge"])
def test_counter_adjustment_rechecks_the_exact_point(kitchen: KitchenActions, event: str) -> None:
    _, held = _hold(kitchen.tins, RIGHT)
    assert kitchen.begin_walk()
    root = COUNTER_STANCE.root
    x = -0.20 if event == "edge" else -1.20
    initial = _holding_frame(0.54, (x, 2.38, 1.05))
    kitchen.observe_frame(initial, 0.54, 100.54, root)
    menu = kitchen.context(0.54, root, NORTH, None)
    centre, right, _ = [o for o in menu.offers if o.region]
    assert not centre.reason
    action = Action(verb="place", target=right.target)
    frame = _holding_frame(0.56, (x + (0.04 if event == "moved" else 0.0), 2.38, 1.05))
    if event == "obstacle":
        # The mug intersects only the adjusted footprint.
        mug = NearbyBody(name="mug", position=(-1.03, 2.40, 0.96), radius_m=0.055)
        a, b, obj, left = frame.objects
        frame = KitchenFrame(objects=(a, b, obj.model_copy(update={"neighbors": (mug,)}), left))
    kitchen.observe_frame(frame, 0.56, 100.56, root)
    current = kitchen.context(0.56, root, NORTH, None)
    with pytest.raises(ValueError):
        current.resolve(action, current.revision)
    with pytest.raises(ValueError):
        kitchen.tins.prepare(action, _neutral(), _neutral(), 0.56, 0.2, 0.4)
    if event != "moved":
        assert current.resolve(Action(verb="place", target=centre.target), current.revision)
    assert held.waiting and held.destination is None
