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

"""Tracker routing, lifecycle, sparse controller input and fail-closed output."""

from __future__ import annotations

from collections.abc import Callable
import importlib.util
from unittest.mock import MagicMock

import numpy as np
from numpy.typing import NDArray
import pytest
from pytest_mock import MockerFixture
from scipy.spatial.transform import Rotation

if importlib.util.find_spec("holosoma_inference") is None:
    pytest.skip("Requires dimos[holosoma]", allow_module_level=True)
pytest.importorskip("onnx")


from dimos.control.holosoma.policy import Tracker
from dimos.control.holosoma.test_policy import tracker as tracker
from dimos.control.tasks.g1_holosoma_task.g1_holosoma_task import G1HolosomaTask
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.robot.unitree.g1._test_reference_helpers import learned_planner as learned_planner
from dimos.robot.unitree.g1.test_holosoma_coordinator import coordinator as coordinator, feedback
from dimos.robot.unitree.g1.test_tin_actions import tin_sample
from dimos.robot.unitree.g1.test_tote_actions import far_tote, scene as tote_scene
from dimos.robot.unitree.g1.tin_program import EDGE, LEFT, RIGHT, TinTransfer
from dimos.robot.unitree.g1.tote_program import ToteProgram
from dimos.robot.unitree.g1.whole_body_coordinator import G1Dex1MotorCoordinator
from dimos.simulation.scenes.kitchen_living.observations import KitchenFrame
from dimos.spec.actions import Action

MotorFixture = tuple[
    G1Dex1MotorCoordinator, list[MotorCommandArray], MagicMock, Tracker, NDArray[np.float64]
]

pytestmark = [
    pytest.mark.parametrize("tracker", ["global_mocap"], indirect=True),
    pytest.mark.parametrize(
        "coordinator", [{"with_grippers": True, "interactive_kitchen": True}], indirect=True
    ),
]


def _pick(
    coordinator: MotorFixture,
    mocker: MockerFixture,
    *,
    tote: bool = False,
    aisle: bool = False,
) -> tuple[G1HolosomaTask, Callable[[bool], None]]:
    c, _, clock, _, q = coordinator
    wall = mocker.patch("time.time", return_value=100.0)
    task = c._tasks["holosoma"]
    assert isinstance(task, G1HolosomaTask) and c._tick_loop is not None
    spawn = (*EDGE.root[:2], 0.0, *Rotation.from_euler("z", EDGE.heading).as_quat())

    # The fixture keeps the joints at the checkpoint default. Put that
    # specific stance on the floor instead of hovering the simulated feet.
    assert task.kinematics is not None
    height = 0.035 - task.kinematics.local(q).positions[2, 2]

    def observe(held: bool) -> None:
        assert c._tick_loop is not None
        clock.return_value += 0.02
        wall.return_value += 0.02
        feedback(c, q, stamp=clock.return_value, position=(0.0, 0.0, height))
        if tote:
            sample = (
                tote_scene(wall.return_value, height=0.8, support=0, grip=15)
                if held
                else tote_scene(wall.return_value)
            )
            c.object_contacts.transport.publish(KitchenFrame(objects=(sample,)))
            c._tick_loop._tick()
            return
        right = (
            tin_sample(RIGHT, wall.return_value, lift=0.052, hand="right", pinch=True, support=0)
            if held
            else tin_sample(RIGHT, wall.return_value)
        )
        objects = tuple(
            sample.model_copy(update={"main_pose": spawn})
            for sample in (right, tin_sample(LEFT, wall.return_value))
        )
        if aisle:
            near = tote_scene(wall.return_value).model_copy(update={"main_pose": spawn})
            objects = (*objects, near, far_tote(near))
        c.object_contacts.transport.publish(KitchenFrame(objects=objects))
        c._tick_loop._tick()

    for _ in range(26):
        observe(False)
    pick = Action(verb="pick", target="tote_sand" if tote else RIGHT.name)
    c.start_action(pick, c.action_context().revision)
    observe(False)
    assert task.execution and isinstance(
        task.execution.program, ToteProgram if tote else TinTransfer
    )
    program = task.execution.program
    program.index = next(i for i, stage in enumerate(program.stages) if stage.name == "lift")
    program.reference_end = clock.return_value - 0.6
    for _ in range(12 if tote else 1):
        observe(True)
    ctx = c.action_context()
    assert ctx.state == ("lifted" if tote else RIGHT.held) and ctx.drive_reason is None
    assert ctx.possession and ctx.possession.state == "held"
    assert task.global_reference is not None
    return task, observe


@pytest.mark.parametrize("release", ["neutral", "expire", "stop"])
@pytest.mark.parametrize("tote", [False, True])
def test_driving_during_a_verified_table_grasp_keeps_the_placement_live(
    coordinator: MotorFixture,
    mocker: MockerFixture,
    release: str,
    tote: bool,
) -> None:
    c = coordinator[0]
    task, observe = _pick(coordinator, mocker, tote=tote)
    assert task.execution and task.global_reference
    program = task.execution.program
    assert isinstance(program, (TinTransfer, ToteProgram))
    ctx = c.action_context()
    before = task.global_reference.window(np.zeros(3), [0]).positions[0, 5].copy()
    # The first twist also selects walking implicitly, as with Desktop W/A/S/D.
    if not tote or release == "expire":
        assert c.task_invoke("holosoma", "set_mode", {"mode": "walk"})
    velocity = Twist(linear=[-0.2, 0, 0])
    first_opening = program.openings[1]
    c.twist_command.transport.publish(velocity)
    observe(True)
    assert task.execution.running and program.waiting and task.mode == "walk"
    if tote:
        assert task.grippers[0].opening == task.grippers[1].opening == 0
    assert task.grippers[1].opening == first_opening
    moved = task.global_reference.window(np.zeros(3), [0]).positions[0, 5]
    assert moved[0] < before[0] and moved[2] > before[2]
    # Continue past the slow lift. Per-tick loads and wrist corrections must
    # not reset the footstep clock or end the original grasp.
    for _ in range(72):
        c.twist_command.transport.publish(velocity)
        observe(True)
    assert task.status()["world_reference"]["reference_mode"] == "five_point"
    assert task.grippers[1].opening == program.openings[1] <= first_opening
    assert task.execution.running and program.waiting
    assert c.action_context().current == ctx.current
    assert all(o.reason for o in c.action_context().offers)
    if release == "stop":
        c.set_estop(True)
        assert not task.execution.running and not task.command.any()
        return
    if release == "neutral":
        c.twist_command.transport.publish(Twist())
    else:
        for _ in range(8):
            observe(True)
    stopped = task.global_reference.position.copy()
    observe(True)
    np.testing.assert_array_equal(task.global_reference.position, stopped)
    assert not task.command.any() and task.execution.running and program.waiting
    assert task.status()["world_reference"]["reference_mode"] == "three_point"
    menu = c.action_context()
    with pytest.raises(ValueError, match="expired"):
        menu.resolve(Action(verb="place", target=RIGHT.name + "_out"), ctx.revision)
    place = next(o for o in menu.offers if not o.reason)
    assert place.verb == "place" and place.object_name == "Sorting table"
    c.start_action(Action(verb=place.verb, target=place.target), menu.revision)
    observe(True)
    assert task.mode == "trajectory" and task.execution.running
    assert not program.waiting and program.phase == ("preplace" if tote else "place")
    assert task.grippers[1].opening == program.openings[1] < 1
    c.twist_command.transport.publish(velocity)
    assert not task.command.any()
    c.task_invoke("holosoma", "stop_motion")
    assert not task.execution.running
    c.twist_command.transport.publish(velocity)
    assert not task.command.any()


@pytest.mark.parametrize("event", ["cancel", "drive", "stop", "estop", "gripper"])
def test_operator_has_priority_during_a_crossing(
    coordinator: MotorFixture,
    mocker: MockerFixture,
    event: str,
) -> None:
    c = coordinator[0]
    task, observe = _pick(coordinator, mocker, aisle=True)
    assert task.global_reference and task.kitchen and task.execution
    ctx = c.action_context()
    pick = ctx.current
    assert pick and pick.state == "succeeded"
    visit = c.start_action(Action(verb="navigate", target="tin_1/counter"), ctx.revision)
    assert visit.state == "running" and visit.id != pick.id
    initial = task.global_reference.position.copy()
    for _ in range(10):
        observe(True)
    # Backing away makes forward progress in task time without ever
    # latching the velocity as if it came from the operator's stick.
    assert task.global_reference.position[0] < initial[0] - 0.005
    assert not task.command.any() and task.execution.running
    assert task.grippers[1].opening < 1 and task.kitchen.carry
    possession = c.action_context().possession
    assert possession and possession.pickup == pick
    with pytest.raises(ValueError, match="no longer current"):
        c.cancel_action(pick.id)

    reverse = Twist(linear=[-0.2, 0, 0])
    if event == "estop":
        c.set_estop(True)
    elif event == "stop":
        c.task_invoke("holosoma", "stop_motion")
    elif event == "drive":
        c.twist_command.transport.publish(reverse)
    elif event == "gripper":
        c.right_gripper_command.transport.publish(Float32(data=1.0))
    else:
        assert c.cancel_action(visit.id).state == "cancelled"

    assert not task.command.any() and not task.kitchen.tins.walk
    if event in ("estop", "stop", "gripper"):
        assert not task.execution.running
        return

    stopped = task.global_reference.position.copy()
    observe(True)
    assert c.cancel_action(visit.id).state == "cancelled"
    assert task.execution.running and task.execution.program.waiting
    np.testing.assert_array_equal(task.global_reference.position, stopped)
    if event == "drive":
        c.twist_command.transport.publish(reverse)
        observe(True)
        assert not task.command.any()
        np.testing.assert_array_equal(task.global_reference.position, stopped)
        c.twist_command.transport.publish(Twist())
    c.twist_command.transport.publish(reverse)
    observe(True)
    assert task.global_reference.position[0] < stopped[0]
    assert task.kitchen.carry and task.grippers[1].opening < 1


def test_grip_loss_cannot_leave_a_latent_velocity_or_mask_the_cause(
    coordinator: MotorFixture,
    mocker: MockerFixture,
) -> None:
    c = coordinator[0]
    task, observe = _pick(coordinator, mocker, aisle=True)
    assert task.global_reference and task.kitchen and task.execution
    visit = c.start_action(
        Action(verb="navigate", target="tin_1/counter"), c.action_context().revision
    )
    observe(True)
    observe(False)
    assert not task.kitchen.tins.walk and not task.command.any()
    ctx = c.action_context()
    assert ctx.current and ctx.current.id == visit.id
    assert ctx.current.state in ("cancelled", "failed")
    assert ctx.current.detail and "operator" not in ctx.current.detail.lower()
    assert not task.execution.running
    observe(False)
    assert not task.command.any()
