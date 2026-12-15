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

"""Behaviour every MotionBackend must share, run against each backend."""

from collections.abc import Callable
from dataclasses import replace
from itertools import pairwise
from pathlib import Path

import numpy as np
import pytest

from dimos.manipulation.planning.backends.drake import DrakeBackend
from dimos.manipulation.planning.backends.mock import MockMotionBackend
from dimos.manipulation.planning.backends.motion_backend import MotionBackend
from dimos.manipulation.planning.groups.models import (
    PlanningGroupDefinition,
    PlanningGroupSelection,
)
from dimos.manipulation.planning.planners.config import CartesianPathConfig
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.manipulation.planning.spec.enums import ObstacleType, PlanningStatus
from dimos.manipulation.planning.spec.models import Obstacle
from dimos.manipulation.planning.spec.validation import PreparedRobotModel, prepare_robot_model
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.assets.model import RobotModel
from dimos.utils.transform_utils import pose_to_matrix

# Two revolute joints turning about z, 1 m apart; only the base has collision geometry.
_URDF = """
<robot name="chain">
  <link name="base_link">
    <collision><geometry><box size="0.4 0.4 0.4"/></geometry></collision>
  </link>
  <link name="link1"/>
  <link name="tool0"/>
  <joint name="joint1" type="revolute">
    <parent link="base_link"/><child link="link1"/>
    <origin xyz="1 0 0" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="1" velocity="1"/>
  </joint>
  <joint name="joint2" type="revolute">
    <parent link="link1"/><child link="tool0"/>
    <origin xyz="1 0 0" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="1" velocity="1"/>
  </joint>
</robot>
"""
_JOINTS = ["joint1", "joint2"]
_TIP = "tool0"
# Not "world", so a backend that ignores its world frame fails.
_WORLD = "map"


def _mock_without_cartesian() -> MockMotionBackend:
    backend = MockMotionBackend(_WORLD)
    backend.supports_cartesian = False
    return backend


def _roboplan() -> MotionBackend:
    # RoboPlan's planners ship in the planning extra, which only the self-hosted runner installs.
    roboplan = pytest.importorskip("dimos.manipulation.planning.backends.roboplan")
    backend: MotionBackend = roboplan.RoboPlanBackend(_WORLD)
    return backend


def _drake() -> MotionBackend:
    # Drake ships in the planning extra, which only the self-hosted runner installs.
    pytest.importorskip("pydrake")
    return DrakeBackend(_WORLD)


ROBOPLAN = pytest.param(_roboplan, id="roboplan", marks=pytest.mark.self_hosted)
DRAKE = pytest.param(_drake, id="drake", marks=pytest.mark.self_hosted)
BACKENDS = [pytest.param(lambda: MockMotionBackend(_WORLD), id="mock"), ROBOPLAN, DRAKE]
# DrakeWorld cannot attach an obstacle to a link.
BACKENDS_THAT_CARRY = [param for param in BACKENDS if param.id != "drake"]
BACKENDS_WITHOUT_CARTESIAN = [
    pytest.param(_mock_without_cartesian, id="mock-no-cartesian"),
    DRAKE,
]


@pytest.fixture
def model(tmp_path: Path) -> PreparedRobotModel:
    path = tmp_path / "chain.urdf"
    path.write_text(_URDF)
    config = RobotModelConfig(
        model=RobotModel.from_file(path).with_default_joint_acceleration_limit(2.0),
        base_pose=PoseStamped(position=[0, 0, 0], orientation=[0, 0, 0, 1]),
        joint_names=_JOINTS,
        base_link="base_link",
        planning_groups=[PlanningGroupDefinition("arm", tuple(_JOINTS), "base_link", _TIP)],
    )
    return prepare_robot_model(config)


@pytest.fixture(params=BACKENDS)
def backend(request: pytest.FixtureRequest, model: PreparedRobotModel) -> MotionBackend:
    make: Callable[[], MotionBackend] = request.param
    backend = make()
    backend.load_model(model)
    backend.set_joint_state(_state(0.0, 0.0))
    return backend


@pytest.fixture
def selection(model: PreparedRobotModel) -> PlanningGroupSelection:
    return PlanningGroupSelection.from_groups(model.planning_groups)


def _state(*positions: float) -> JointState:
    return JointState(name=list(_JOINTS), position=list(positions))


def _box(name: str, x: float, size: float = 0.2) -> Obstacle:
    return Obstacle(
        name=name,
        obstacle_type=ObstacleType.BOX,
        pose=PoseStamped(frame_id=_WORLD, position=[x, 0.0, 0.0], orientation=[0, 0, 0, 1]),
        dimensions=(size, size, size),
    )


def test_joint_plan_runs_from_start_to_goal_in_selection_order(
    backend: MotionBackend, selection: PlanningGroupSelection
) -> None:
    # The goal names its joints in reverse; the trajectory must still follow selection order.
    goal = JointState(name=["joint2", "joint1"], position=[0.5, 0.3])

    plan = backend.plan_to_joints(selection, _state(0.1, -0.2), goal, speed_scale=0.5)

    assert plan.status is PlanningStatus.SUCCESS
    trajectory = plan.trajectory
    assert trajectory.joint_names == _JOINTS
    assert trajectory.points[0].positions == pytest.approx([0.1, -0.2], abs=1e-6)
    assert trajectory.points[-1].positions == pytest.approx([0.3, 0.5], abs=1e-3)
    times = [point.time_from_start for point in trajectory.points]
    assert times[0] == 0.0
    assert all(later > earlier for earlier, later in pairwise(times))


# The mock has no kinematics: every link sits at the origin and IK answers with the seed.
BACKENDS_WITH_KINEMATICS = [param for param in BACKENDS if param.id != "mock"]


@pytest.mark.parametrize("backend", BACKENDS_WITH_KINEMATICS, indirect=True)
def test_ik_answer_puts_the_tip_on_the_target(
    backend: MotionBackend, selection: PlanningGroupSelection
) -> None:
    seed = _state(0.0, 0.1)
    target = backend.get_link_pose(_TIP, _state(0.4, 0.6))
    # A backend that answered with the seed must not pass.
    assert backend.get_link_pose(_TIP, seed).position.distance(target.position) > 0.1

    ik = backend.solve_ik(selection, seed, {"arm": target})

    assert ik.is_success()
    assert ik.joint_state is not None
    assert list(ik.joint_state.name) == _JOINTS
    reached = backend.get_link_pose(_TIP, ik.joint_state)
    assert reached.position.distance(target.position) == pytest.approx(0.0, abs=2e-3)
    # joint2 turns the tip in place, so position alone would accept the wrong joint2.
    assert reached.orientation.angle_to(target.orientation) == pytest.approx(0.0, abs=2e-2)


def test_link_pose_is_in_the_world_frame(backend: MotionBackend) -> None:
    assert backend.get_link_pose(_TIP).frame_id == _WORLD
    assert backend.get_link_pose(_TIP, _state(0.4, 0.6)).frame_id == _WORLD


def test_pose_target_outside_the_world_frame_is_refused(
    backend: MotionBackend, selection: PlanningGroupSelection
) -> None:
    start = _state(0.0, 0.0)
    target = backend.get_link_pose(_TIP, _state(0.4, 0.6))
    target.frame_id = "odom"

    assert not backend.solve_ik(selection, start, {"arm": target}).is_success()
    plan = backend.plan_to_poses(selection, start, {"arm": target})
    assert plan.status is PlanningStatus.INVALID_GOAL
    assert plan.trajectory.points == []
    plan = backend.plan_cartesian(selection, start, {"arm": [target]}, CartesianPathConfig())
    assert plan.status is PlanningStatus.INVALID_GOAL
    assert plan.trajectory.points == []


def test_obstacles_are_kept_one_per_name(backend: MotionBackend) -> None:
    assert backend.add_obstacle(_box("box", 2.0))
    assert not backend.add_obstacle(_box("box", 3.0))
    assert backend.replace_obstacle(_box("box", 3.0))
    assert not backend.replace_obstacle(_box("missing", 3.0))

    assert backend.remove_obstacle("box")
    assert not backend.remove_obstacle("box")


def test_obstacle_pose_is_where_it_was_put(backend: MotionBackend) -> None:
    backend.add_obstacle(_box("box", 2.0))

    pose = backend.get_obstacle_pose("box")
    assert pose is not None
    assert pose.position.x == pytest.approx(2.0)
    assert backend.get_obstacle_pose("missing") is None
    assert not backend.attach_obstacle("missing", _TIP)


@pytest.mark.parametrize("backend", BACKENDS_THAT_CARRY, indirect=True)
def test_carried_obstacle_moves_with_its_link(backend: MotionBackend) -> None:
    backend.add_obstacle(_box("box", 2.5))
    in_tip = np.linalg.inv(pose_to_matrix(backend.get_link_pose(_TIP))) @ pose_to_matrix(
        _box("box", 2.5).pose
    )

    with pytest.raises(ValueError):
        backend.attach_obstacle("box", "no_such_link")
    assert backend.attach_obstacle("box", _TIP)
    assert not backend.attach_obstacle("box", _TIP)
    assert not backend.replace_obstacle(_box("box", 3.0))
    backend.set_joint_state(_state(0.4, 0.6))

    pose = backend.get_obstacle_pose("box")
    assert pose is not None
    expected = pose_to_matrix(backend.get_link_pose(_TIP)) @ in_tip
    assert pose_to_matrix(pose) == pytest.approx(expected, abs=1e-6)
    assert backend.remove_obstacle("box")
    assert backend.get_obstacle_pose("box") is None


def test_refused_obstacle_raises_and_keeps_the_scene(backend: MotionBackend) -> None:
    state = _state(0.0, 0.0)
    backend.add_obstacle(_box("cage", 0.0, size=1.0))

    # The refused replacement sits far from the robot: had it been stored, the collision would be gone.
    with pytest.raises(ValueError):
        backend.replace_obstacle(_box("cage", 5.0, size=-1.0))
    with pytest.raises(ValueError):
        backend.add_obstacle(_box("other", 5.0, size=-1.0))

    assert not backend.is_collision_free(state)
    assert not backend.remove_obstacle("other")


# The mock loads no meshes, so it cannot tell a missing file from a real one.
@pytest.mark.parametrize("backend", [ROBOPLAN, DRAKE], indirect=True)
def test_obstacle_the_scene_cannot_load_raises_and_keeps_the_old_one(
    backend: MotionBackend, tmp_path: Path
) -> None:
    backend.add_obstacle(_box("cage", 0.0, size=1.0))
    missing = replace(
        _box("cage", 5.0), obstacle_type=ObstacleType.MESH, mesh_path=str(tmp_path / "no.stl")
    )

    with pytest.raises(ValueError):
        backend.replace_obstacle(missing)

    assert not backend.is_collision_free(_state(0.0, 0.0))


def test_obstacle_around_the_base_makes_the_robot_collide(backend: MotionBackend) -> None:
    state = _state(0.0, 0.0)
    assert backend.is_collision_free(state)

    backend.add_obstacle(_box("cage", 0.0, size=1.0))
    assert not backend.is_collision_free(state)

    backend.clear_obstacles()
    assert backend.is_collision_free(state)


def test_plan_from_a_colliding_start_is_refused(
    backend: MotionBackend, selection: PlanningGroupSelection
) -> None:
    backend.add_obstacle(_box("cage", 0.0, size=1.0))

    plan = backend.plan_to_joints(selection, _state(0.0, 0.0), _state(0.3, 0.5))

    assert plan.status is PlanningStatus.COLLISION_AT_START
    assert plan.trajectory.points == []


@pytest.mark.parametrize("backend", BACKENDS_WITHOUT_CARTESIAN, indirect=True)
def test_unsupported_goal_kind_comes_back_as_a_status(
    backend: MotionBackend, selection: PlanningGroupSelection
) -> None:
    step = Transform(translation=Vector3(0.0, 0.1, 0.0))

    plan = backend.plan_cartesian(
        selection, _state(0.0, 0.0), {"arm": (Transform.identity(), step)}, CartesianPathConfig()
    )

    assert plan.status is PlanningStatus.UNSUPPORTED
    assert plan.trajectory.points == []
    assert plan.message
