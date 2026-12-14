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

"""The robot API on the fake RoboDojo env: geometry helpers, and a scripted pick through
the standard X5 stack (coordinator, ManipulationModule, robot-use module)."""

from collections.abc import Iterator
import inspect
import json
import math
from pathlib import Path
import time
from typing import Any
import uuid

import numpy as np
import pytest
from pytest_mock import MockerFixture

from dimos.agents.capabilities import CAP_MOVEMENT, CapabilityRegistry
from dimos.agents.robot_use import types as api
from dimos.agents.robot_use.client import robot_error
from dimos.agents.robot_use.episode import EpisodeContext, EpisodeEndedError
from dimos.agents.robot_use.robot import gripper_rotation, jaw_and_pitch, wrap180
from dimos.agents.robot_use.test_robot_perception import (
    begin,
    fk_cameras,
    module_outside_a_stack,
    snapshot_from_obs,
)
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.global_config import global_config
from dimos.manipulation.manipulation_module import ManipulationModule
from dimos.models.segmentation.fake_sam3 import FakeSam3Segmentation
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.robot.manipulators.arx_x5.blueprints.agentic import robodojo_stack
from dimos.robot.manipulators.arx_x5.config import SIDES, x5_description_missing
from dimos.robot.manipulators.arx_x5.robot_use import X5RobotUseModule, x5_robot_use_arms
from dimos.simulation.robodojo.fake_connection import FakeRoboDojoConnection
from dimos.simulation.robodojo.observation import parse_task
from dimos.simulation.robodojo.rig import ROBODOJO_RIG
from dimos.simulation.robodojo.testing import FakeTaskEnv, RoboDojoKinematics
from dimos.utils.transform_utils import matrix_to_pose

_X5_MISSING = x5_description_missing()
needs_x5 = pytest.mark.skipif(_X5_MISSING is not None, reason=str(_X5_MISSING))


@pytest.fixture(scope="module")
def kinematics() -> RoboDojoKinematics:
    return RoboDojoKinematics()


robot_use = pytest.fixture(module_outside_a_stack)


def _context(
    tmp_path: Path, kinematics: RoboDojoKinematics, arms: Any = None, events: Any = None
) -> EpisodeContext:
    """An episode on the fake env's first observation, without a step taken."""
    obs = FakeTaskEnv(kinematics, step_lim=50, boxes=[]).get_obs()
    snapshots = [snapshot_from_obs(obs)]
    return EpisodeContext(
        arms=arms,
        task=parse_task(obs),
        snapshots=lambda: snapshots,
        log_dir=tmp_path,
        events=events or (lambda kind, data: None),
        cameras=fk_cameras(kinematics, snapshots),
        table_z=ROBODOJO_RIG.table_z,
    )


@needs_x5
def test_pixels_convert_in_batches_and_spots_act_as_points(
    robot_use: X5RobotUseModule, tmp_path: Path, kinematics: RoboDojoKinematics
) -> None:
    begin(robot_use, _context(tmp_path, kinematics))  # the geometry helpers never move
    spot = robot_use.to_world("head", (320.0, 300.0))
    assert isinstance(spot, api.Spot)
    x, y, z = spot
    assert np.allclose(np.array(spot), [x, y, z])
    many = robot_use.to_world("head", np.array([[320.0, 300.0], [100.0, 400.0]]))
    assert isinstance(many, np.ndarray)
    assert many.shape == (2, 3) and np.allclose(many[0], spot.xyz, atol=1e-3)
    back = robot_use.to_pixel(many, "head")
    assert isinstance(back, np.ndarray)
    assert back.shape == (2, 2) and np.allclose(back, [[320, 300], [100, 400]], atol=0.5)


def test_the_robot_api_is_the_module_s_rpcs_with_their_own_signatures() -> None:
    assert set(api.PUBLIC_METHODS + api.INTERNAL_METHODS) <= set(X5RobotUseModule.rpcs)
    look = X5RobotUseModule.look
    assert list(inspect.signature(look).parameters) == [
        "self", "cams", "marks", "masks", "grid", "crop"
    ]  # fmt: skip
    assert look.__doc__ and look.__doc__.startswith("Take pictures now")


class _EndedArms:
    """Arms of an episode that ended: every motion is refused."""

    def wait(self, steps: int) -> int:
        raise EpisodeEndedError("the episode is over")


@needs_x5
def test_robot_calls_are_logged_and_fail_with_robot_errors(
    robot_use: X5RobotUseModule, tmp_path: Path, kinematics: RoboDojoKinematics
) -> None:
    events: list[tuple[str, dict[str, Any]]] = []
    context = _context(
        tmp_path, kinematics, _EndedArms(), lambda kind, data: events.append((kind, data))
    )
    begin(robot_use, context)

    robot_use.to_pixel([0.1, 0.05, 0.8])
    assert events == [
        (
            "robot_call",
            {
                "name": "to_pixel",
                "args": ([0.1, 0.05, 0.8], None),
                "kwargs": {},
                "arguments": {"xyz": [0.1, 0.05, 0.8], "cam": None},
            },
        ),
        (
            "robot_result",
            {
                "name": "to_pixel",
                "result": events[1][1]["result"],
                "value": events[1][1]["value"],
            },
        ),
    ]
    # The structured result is plain JSON (the live view reads it).
    json.dumps(events[1][1]["value"])
    with pytest.raises(api.RobotError, match="^the episode is over$"):
        robot_use.wait(5)
    with pytest.raises(api.RobotError, match="^robot.wait: invalid literal"):
        robot_use.wait("five")  # type: ignore[arg-type]
    with pytest.raises(api.RobotError, match="^unknown camera 'top'"):
        robot_use.camera("top")
    with pytest.raises(TypeError):  # not the robot API's signature: a plain call's error
        robot_use.wait(5, 6)  # type: ignore[call-arg]
    assert [kind for kind, _ in events[2:]] == ["robot_call", "robot_error"] * 3
    assert events[3] == ("robot_error", {"name": "wait", "error": "the episode is over"})


class _Referee:
    """McpServer's capability RPCs (``CapabilitySpec``) on a registry of the test's own."""

    def __init__(self) -> None:
        self.registry = CapabilityRegistry()
        self.acquired: list[str] = []

    def acquire_capabilities(
        self, caps: list[str], holder: str, token: str, timeout: float
    ) -> list[str] | None:
        self.acquired.append(holder)
        conflict = self.registry.acquire(caps, tool_name=holder, token=token)
        return None if conflict is None else list(conflict)

    def release_capabilities(self, token: str) -> list[str]:
        return self.registry.release_by_token(token)


@needs_x5
def test_moving_calls_hold_the_movement_capability(
    robot_use: X5RobotUseModule, tmp_path: Path, kinematics: RoboDojoKinematics
) -> None:
    """A move holds ``movement`` while it runs, so it and the movement skills
    (``ManipulationSkills``) never drive the arms at once; looking holds nothing."""
    referee = _Referee()
    robot_use._capabilities = referee
    begin(robot_use, _context(tmp_path, kinematics, _EndedArms()))

    robot_use.to_pixel([0.1, 0.05, 0.8])
    assert referee.acquired == []

    referee.registry.acquire([CAP_MOVEMENT], tool_name="move_to_pose", token="skill")
    with pytest.raises(api.NotExecuted, match="being moved by 'move_to_pose'"):
        robot_use.wait(5)

    referee.registry.release_by_token("skill")
    with pytest.raises(api.RobotError, match="^the episode is over$"):
        robot_use.wait(5)  # it got the capability and ran
    assert referee.acquired == ["robot.wait", "robot.wait"]
    assert referee.registry.snapshot() == {}


TABLE_Z = 0.765
#: A 6 x 4 x 5 cm block, turned 20 degrees, in front of the right arm.
BLOCK = ((0.2, 0.1, TABLE_Z + 0.025), (0.06, 0.04, 0.05), 20.0)


class _Robot:
    """The robot API as a code agent calls it: ``X5RobotUseModule.<method>`` over RPC."""

    def __init__(self, module: Any) -> None:
        self._module = module

    def __call__(self, name: str, *args: Any, **kwargs: Any) -> Any:
        try:
            return getattr(self._module, name)(*args, **kwargs)
        except Exception as error:
            raise robot_error(name, error) from None


@pytest.fixture
def stack(tmp_path: Path, mocker: MockerFixture) -> Iterator[tuple[_Robot, Any, Any]]:
    """RoboDojo's X5 stack on the fake env, its episode running; the robot, the env and
    ManipulationModule."""
    mocker.patch.object(global_config, "viewer", "none")
    mocker.patch.object(global_config, "zenoh_domain", f"pytest-{uuid.uuid4().hex[:12]}")
    blueprint = robodojo_stack(
        FakeSam3Segmentation.blueprint(colors={"magenta": (255, 0, 255)}, tolerance=49),
        connection=FakeRoboDojoConnection,
        log_root=tmp_path,
        boxes=[BLOCK],
        step_limit=600,
        instruction="Pick up the block.",
    )
    coordinator = ModuleCoordinator.build(blueprint)
    try:
        env = coordinator.get_instance(FakeRoboDojoConnection)
        env.run_episode()
        robot = _Robot(coordinator.get_instance(X5RobotUseModule))
        deadline = time.monotonic() + 60.0
        while robot("task")["step_limit"] is None:  # the first reading starts the episode
            assert time.monotonic() < deadline, "the episode did not start"
            time.sleep(0.1)
        yield robot, env, coordinator.get_instance(ManipulationModule)
    finally:
        coordinator.stop()


@needs_x5
def test_a_scripted_pick_runs_on_the_standard_stack(stack: tuple[_Robot, Any, Any]) -> None:
    robot, env, _ = stack
    (center, size, yaw) = BLOCK
    top = center[2] + size[2] / 2
    above = [center[0], center[1], top + 0.08]

    assert robot("gripper", "right", 1.0).width == pytest.approx(1.0, abs=0.01)
    plan = robot("check", "right", above, jaw=yaw + 90)
    assert plan.reachable and plan.path in ("line", "swing") and plan.home_steps > 0
    before = robot("state").step
    m1 = robot("goto", "right", above, jaw=yaw + 90)
    assert m1.ok and m1.stop == "reached" and m1.error_mm < 5.0
    assert m1.steps == robot("state").step - before
    assert abs(m1.steps - plan.steps) <= 3  # the dry run prices the move
    m2 = robot("goto", "right", by=[0, 0, -0.05], path="line", jaw=None)
    assert m2.ok and m2.tip[2] == pytest.approx(above[2] - 0.05, abs=0.005)
    grip = robot("gripper", "right", 0.0)
    assert grip.width < 0.05 and not grip.holding  # the fake env has no object physics
    m3 = robot("goto", "right", by=[0, 0, 0.08], path="line", jaw=None)
    assert m3.ok and m3.tip[2] == pytest.approx(m2.tip[2] + 0.08, abs=0.005)
    assert robot("wait", 5) == 5

    with pytest.raises(api.NotExecuted):  # far past the table's end: nothing moves
        robot("goto", "right", [0.2, 0.9, 0.9])

    homes = robot("home")
    assert [move.ok for move in homes] == [True, True]
    assert homes[0].steps == 0  # the left arm never left
    state = robot("state")
    assert np.allclose(state.right.joints, 0.0, atol=0.01)
    fake = env.env_state()
    assert fake["steps"] == state.step < 90
    assert np.allclose(fake["q"], 0.0, atol=0.01)


def _tip_errors(robot: _Robot, env: Any, kinematics: RoboDojoKinematics) -> list[float]:
    """How far ``state()``'s grasp points (from tf) are from the fake env's ground truth (FK
    of its joints): the largest position (mm) and angle (deg) errors."""
    state = robot("state")
    q = np.array(env.env_state()["q"])
    mm, deg = 0.0, 0.0
    for side in SIDES:
        arm = getattr(state, side)
        pose = kinematics.tip_pose(q, side)
        jaw, pitch, _ = jaw_and_pitch(pose[:3, :3], x5_robot_use_arms()[side])
        mm = max(mm, 1000 * float(np.linalg.norm(np.array(arm.tip) - pose[:3, 3])))
        deg = max(deg, abs(wrap180(arm.yaw_deg - jaw)), abs(arm.pitch_deg - pitch))
    return [mm, deg]


def _fk_gap(
    planner: Any,
    env: Any,
    kinematics: RoboDojoKinematics,
    side: str,
    xyz: list[float],
    jaw: float,
    pitch: float,
) -> float:
    """The arm gap as the robot API once computed it: FK of the end of a dry-run plan to
    ``xyz`` (tilted to ``pitch``, approaching away from the arm's base), the other arm where
    it is."""
    base = np.array(getattr(ROBODOJO_RIG, f"{side}_base_xyz"))
    heading = math.degrees(math.atan2(xyz[1] - base[1], xyz[0] - base[0]))
    poses = []
    for roll in (0.0, 180.0):
        target = np.eye(4)
        target[:3, :3] = gripper_rotation(jaw + roll, pitch, heading, x5_robot_use_arms()[side])
        target[:3, 3] = xyz
        pose = matrix_to_pose(target)
        poses.append(
            PoseStamped(frame_id="world", position=pose.position, orientation=pose.orientation)
        )
    result = planner.move_to_pose(poses=poses, planning_group=f"{side}_arm", execute=False)
    plan = result.plan.plan
    assert plan is not None
    q = np.array(env.env_state()["q"])
    index = {name: i for i, name in enumerate(kinematics.joint_names)}
    end = plan.trajectory.points[-1].positions
    for name, value in zip(plan.trajectory.joint_names, end, strict=True):
        q[index[name.rsplit("/", 1)[-1]]] = value
    return float(
        np.linalg.norm(
            kinematics.tip_pose(q, "left")[:3, 3] - kinematics.tip_pose(q, "right")[:3, 3]
        )
    )


@needs_x5
def test_grasp_points_come_from_tf_and_match_the_ground_truth(
    stack: tuple[_Robot, Any, Any], kinematics: RoboDojoKinematics
) -> None:
    robot, env, planner = stack
    (center, size, yaw) = BLOCK
    above = [center[0], center[1], center[2] + size[2] / 2 + 0.08]
    left_spot = [-0.2, -0.05, 0.85]

    errors = [_tip_errors(robot, env, kinematics)]  # both arms folded
    gaps = []
    check = robot("check", "right", above, jaw=yaw + 90)
    gaps.append(
        (
            check.gap_to_other_arm_m,
            _fk_gap(planner, env, kinematics, "right", above, yaw + 90, check.pitch),
        )
    )
    assert robot("goto", "right", above, jaw=yaw + 90).ok
    errors.append(_tip_errors(robot, env, kinematics))
    check = robot("check", "left", left_spot, jaw=0.0)
    gaps.append(
        (
            check.gap_to_other_arm_m,
            _fk_gap(planner, env, kinematics, "left", left_spot, 0.0, check.pitch),
        )
    )
    assert robot("goto", "left", left_spot, pitch=45.0).ok
    errors.append(_tip_errors(robot, env, kinematics))

    for mm, deg in errors:
        assert mm < 0.5 and deg < 0.1, errors
    for gap, fk in gaps:
        assert gap is not None and abs(gap - fk) < 0.002, gaps
