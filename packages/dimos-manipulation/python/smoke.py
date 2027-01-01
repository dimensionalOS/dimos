# Copyright 2026-2027 Dimensional Inc.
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

"""Smoke test of an installed dimos-manipulation.

bin/check-packages runs it in an environment that holds only the wheel and what it declares.
"""

from dimos.manipulation.planning.backends.roboplan import RoboPlanBackend
from dimos.manipulation.planning.groups.models import PlanningGroupDefinition
from dimos.manipulation.planning.groups.registry import PlanningGroupRegistry
from dimos.manipulation.planning.spec.config import RobotModelConfig
from dimos.manipulation.planning.spec.enums import ObstacleType
from dimos.manipulation.planning.spec.models import Obstacle
from dimos.manipulation.planning.spec.validation import prepare_robot_model
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.assets.model import RobotModel

# Where each joint of the arm sits on the link before it, and the axis it turns about.
JOINTS = [
    ("0 0 0.25", "0 0 1"),
    ("0 0 0.05", "0 1 0"),
    ("0 0 0.2", "0 0 1"),
    ("0 0 0.1", "0 1 0"),
    ("0.2 0 0", "1 0 0"),
    ("0.1 0 0", "0 1 0"),
    ("0 0 -0.08", "0 0 1"),
]
NAMES = [f"joint{joint_index}" for joint_index in range(1, len(JOINTS) + 1)]
TIP = f"link{len(JOINTS)}"
URDF = (
    '<robot name="arm">'
    + "".join(
        f'<link name="link{link_index}"><collision><geometry><box size="0.04 0.04 0.04"/></geometry>'
        "</collision></link>"
        for link_index in range(len(JOINTS) + 1)
    )
    + "".join(
        f'<joint name="joint{joint_index}" type="revolute"><parent link="link{joint_index - 1}"/>'
        f'<child link="link{joint_index}"/><origin xyz="{place}"/><axis xyz="{axis}"/>'
        '<limit lower="-2.8" upper="2.8" effort="50" velocity="3"/></joint>'
        for joint_index, (place, axis) in enumerate(JOINTS, start=1)
    )
    + "</robot>"
)

if __name__ == "__main__":
    config = RobotModelConfig(
        model=RobotModel.from_urdf_string(URDF).with_default_joint_acceleration_limit(2.0),
        joint_names=NAMES,
        base_link="link0",
        planning_groups=[PlanningGroupDefinition("manipulator", tuple(NAMES), "link0", TIP)],
    )
    # RoboPlan holds the scene and plans the path. Pink solves the inverse kinematics.
    backend = RoboPlanBackend("world")
    backend.load_model(prepare_robot_model(config))
    home = JointState(name=NAMES, position=[0.0] * len(NAMES))
    backend.set_joint_state(home)
    box = PoseStamped(frame_id="world", position=[0.3, 0.3, 0.2])
    assert backend.add_obstacle(Obstacle("box", ObstacleType.BOX, box, (0.1, 0.1, 0.1)))

    selection = PlanningGroupRegistry(config.planning_groups).select(("manipulator",))
    group = selection.groups[0]
    reach = JointState(name=NAMES, position=[0.3, -0.2, 0.1, 0.5, 0.0, -0.7, 0.2])
    target = backend.get_link_pose(TIP, reach)

    solution = backend.solve_ik(selection, home, {group.id: target})
    assert solution.joint_state is not None, solution.message
    plan = backend.plan_to_poses(selection, home, {group.id: target}, speed_scale=0.5)
    assert plan.is_success(), plan.message
    assert all(backend.is_collision_free(state) for state in plan.path)
    miss = backend.get_link_pose(TIP, plan.path[-1]).position.distance(target.position)
    print(f"{len(plan.path)} states, {len(plan.trajectory.points)} points, {miss * 1000:.2f} mm")
    assert miss < 0.002
