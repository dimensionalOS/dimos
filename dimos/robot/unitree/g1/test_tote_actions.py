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

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.control.holosoma.policy import KeypointPoses
from dimos.control.holosoma.reference import FivePointTrajectory
from dimos.robot.unitree.g1.tote_actions import ApartmentFrame, Measurement, ToteActions
from dimos.robot.unitree.g1.tote_execution import TASK_OBJECT, ToteExecution
from dimos.sim2.contacts import ContactForce, ContactSnapshot
from dimos.simulation.scenes.kitchen_living.observations import KitchenObject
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
    frame = ApartmentFrame.from_object(scene())
    rng = np.random.default_rng(42)
    points = KeypointPoses(
        rng.normal(size=(6, 3)), Rotation.random(6, random_state=rng).as_quat(scalar_first=True)
    )
    world = frame.world(points)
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
    with pytest.raises(ValueError, match="approach"):
        actions.context(1, root + np.array([0.25, 0, 0]), quat, None).resolve(pick, ctx.revision)
    actions.observe(scene(101).model_copy(update={"size": (0.4, 0.3, 0.2)}), 2, 101)
    with pytest.raises(ValueError, match="30 x 20"):
        actions.fresh(2)


def test_hand_choice_waits_for_evidence_and_does_not_open_on_loss() -> None:
    actions = ToteActions()
    actions.observe(scene(), 1, 100)
    start = KeypointPoses(np.zeros((6, 3)), np.tile([1.0, 0, 0, 0], (6, 1)))
    program = actions.prepare(start, 1)
    run = ToteExecution(program, "odom", 1, actions.digest)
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


@pytest.mark.parametrize("gap", [False, True])
def test_release_verdict_is_latched_before_the_next_observation(gap: bool) -> None:
    actions = ToteActions()
    actions.observe(scene(), 1, 100)
    start = KeypointPoses(np.zeros((6, 3)), np.tile([1.0, 0, 0, 0], (6, 1)))
    program = actions.prepare(start, 1)
    run = ToteExecution(program, "odom", 1, actions.digest)
    actions.start(Action(verb="pick", target="tote_sand"), run)
    program.index = 5
    program.waiting = True
    actions.refresh()
    actions.start(Action(verb="place", target="source"), run)
    program.index = len(program.stages) - 1
    assert program.phase == "settle"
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
