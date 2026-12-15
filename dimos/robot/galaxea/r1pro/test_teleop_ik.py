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

"""R1Pro posture preference and tracking with an explicitly positioned torso."""

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.control.contract.limits import limits
from dimos.control.task import ControlMode, CoordinatorState, JointStateSnapshot
from dimos.control.tasks.joint_impedance_task.joint_impedance_task import (
    JointImpedanceTask,
    JointImpedanceTaskParams,
)
from dimos.control.tasks.pose_target_ik import PoseTargetIKTaskConfig
from dimos.control.tasks.registry import control_task_registry
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.galaxea.r1pro.blueprints.teleop.r1pro_joylo_inputs import _webxr_blueprint
from dimos.robot.galaxea.r1pro.blueprints.teleop.r1pro_joylo_real import make_joylo_real
from dimos.robot.galaxea.r1pro.blueprints.teleop.r1pro_vr_teleop import (
    R1PRO_VR_TARGET_FRAMES,
    R1PRO_VR_TASK_NAME,
)
from dimos.robot.galaxea.r1pro.config import R1PRO_HOME_POSE
from dimos.robot.galaxea.r1pro.connection import R1ProConnectionConfig
from dimos.robot.galaxea.r1pro.impedance import joylo_impedance_task
from dimos.robot.galaxea.r1pro.joylo import ARMS, TORSO, UPPER
from dimos.robot.galaxea.r1pro.teleop_coordinator import shared_teleop_tasks
from dimos.robot.galaxea.r1pro.teleop_ik import (
    ELBOW_MARGIN,
    R1ProHeadsetSolver,
    R1ProPinkPoseTargetSolver,
    R1ProSpringTeleopIKTask,
    wrist_range,
)
from dimos.teleop.webxr.arm_calibration import ArmAnchors, CalibrationPose, map_arm
from dimos.teleop.webxr.calibrated_arm import CalibratedArmTeleopModule
from dimos.teleop.webxr.controller_types import Buttons
from dimos.teleop.webxr.extensions import ArmTeleopModule
from dimos.utils.transform_utils import matrix_to_pose, pose_to_matrix


def _solid(blueprint):  # type: ignore[no-untyped-def]
    """autoconnect() gives a MetaBlueprint; its atoms exist once it is solidified."""
    return blueprint.solidify() if hasattr(blueprint, "solidify") else blueprint


def test_elbow_posture_improves_without_moving_grippers_or_torso():
    task = next(t for t in shared_teleop_tasks(dict.fromkeys(UPPER, 1.0)) if t.type == "teleop_ik")
    params = {
        key: value for key, value in task.params.items() if key not in ("bindings", "solver_type")
    }
    frames = tuple(R1PRO_VR_TARGET_FRAMES.values())
    solver = R1ProPinkPoseTargetSolver(
        PoseTargetIKTaskConfig(joint_names=tuple(task.joint_names), target_frames=frames, **params)
    )
    positions = {name: R1PRO_HOME_POSE[name.split("/")[-1]] for name in UPPER}
    positions.update(zip(TORSO, (0.4, -0.6, -0.2, 0.15), strict=True))
    positions["r1pro/left_arm_joint3"] += 0.5
    initial = positions.copy()

    def feedback():
        return JointState(name=list(positions), position=list(positions.values()))

    targets = solver.frame_poses(feedback(), frames)
    for _ in range(400):
        command = solver.step(targets, feedback(), 0.01)
        assert not set(command.name) & set(TORSO)
        positions.update(zip(command.name, command.position, strict=True))
    actual = solver.frame_poses(feedback(), frames)
    for frame in frames:
        assert actual[frame].position.to_list() == pytest.approx(
            targets[frame].position.to_list(), abs=0.002
        )
        assert actual[frame].orientation.angle_to(targets[frame].orientation) < 0.02
    joint = "r1pro/left_arm_joint3"
    home = R1PRO_HOME_POSE["left_arm_joint3"]
    assert abs(positions[joint] - home) < abs(initial[joint] - home) * 0.8
    assert [positions[n] for n in TORSO] == [initial[n] for n in TORSO]


def test_lowering_and_tilting_torso_carries_grippers_without_lifting_arms():
    task = next(t for t in shared_teleop_tasks(dict.fromkeys(UPPER, 1.0)) if t.type == "teleop_ik")
    params = {
        key: value for key, value in task.params.items() if key not in ("bindings", "solver_type")
    }
    frames = tuple(R1PRO_VR_TARGET_FRAMES.values())
    solver = R1ProPinkPoseTargetSolver(
        PoseTargetIKTaskConfig(joint_names=tuple(task.joint_names), target_frames=frames, **params)
    )
    positions = {name: R1PRO_HOME_POSE[name.split("/")[-1]] for name in UPPER}
    neutral = solver.frame_poses(
        JointState(name=list(positions), position=list(positions.values())), frames
    )
    joints = {joint.name: joint for joint in params["robot_model"].model.load().joints}
    body_zero = np.eye(4)
    for name in TORSO:
        body_zero = body_zero @ joints[name].parent_from_child(0)
    # The same hand posture while the body lowers and pitches. Its targets are carried with it.
    for index in range(1, 201):
        fraction = index / 200
        positions.update(
            zip(TORSO, (0.4 * fraction, -0.8 * fraction, -0.2 * fraction, 0), strict=True)
        )
        body = np.eye(4)
        for name in TORSO:
            body = body @ joints[name].parent_from_child(positions[name])
        motion = body @ np.linalg.inv(body_zero)
        targets = {}
        for frame in frames:
            pose = matrix_to_pose(motion @ pose_to_matrix(neutral[frame]))
            targets[frame] = PoseStamped(position=pose.position, orientation=pose.orientation)
        command = solver.step(
            targets, JointState(name=list(positions), position=list(positions.values())), 0.01
        )
        positions.update(zip(command.name, command.position, strict=True))
    actual = solver.frame_poses(
        JointState(name=list(positions), position=list(positions.values())), frames
    )
    for frame in frames:
        assert actual[frame].position.to_list() == pytest.approx(
            targets[frame].position.to_list(), abs=0.002
        )
        assert actual[frame].orientation.angle_to(targets[frame].orientation) < 0.02


def test_elbow_soft_stop_overtravel_recovers_with_a_legal_command():
    task = next(t for t in shared_teleop_tasks(dict.fromkeys(UPPER, 1.0)) if t.type == "teleop_ik")
    params = {
        key: value for key, value in task.params.items() if key not in ("bindings", "solver_type")
    }
    frames = tuple(R1PRO_VR_TARGET_FRAMES.values())
    solver = R1ProPinkPoseTargetSolver(
        PoseTargetIKTaskConfig(joint_names=tuple(task.joint_names), target_frames=frames, **params)
    )
    positions = {name: R1PRO_HOME_POSE[name.split("/")[-1]] for name in UPPER}
    elbow = "r1pro/right_arm_joint4"
    lower = params["robot_model"].model.load().get_joint(elbow).lower
    positions[elbow] = lower - 0.012  # Reproduces the observed 0.7-degree soft-stop drift.
    measured = JointState(name=list(positions), position=list(positions.values()))
    targets = solver.frame_poses(measured, frames)
    command = solver.step(targets, measured, 0.01)
    recovered = dict(zip(command.name, command.position, strict=True))[elbow]
    assert lower <= recovered < lower + 0.02


def test_headset_ik_keeps_the_elbow_bent_and_the_wrist_inside_the_arm_drivers_rule():
    # The arm driver's own J7 range for the right arm (wrist_bounds and hold_pose in
    # ~/dimos-control/src/motion.rs, printed by that code), at J6 = -0.8, -0.6234 and -1.0 rad.
    for j6, driver in (
        (-0.8, (-0.6319557882141928, 0.5450627466837076)),
        (-0.6234, (-0.7259003923755988, 0.6886800110536165)),
        (-1.0, (-0.5486829975672407, 0.4337039777243542)),
    ):
        assert wrist_range(j6, right=True) == pytest.approx(driver, abs=1e-12)
    task = next(t for t in shared_teleop_tasks(dict.fromkeys(UPPER, 1.0)) if t.type == "teleop_ik")
    params = {k: v for k, v in task.params.items() if k not in ("bindings", "solver_type")}
    assert task.params["solver_type"] is R1ProHeadsetSolver
    frames = tuple(R1PRO_VR_TARGET_FRAMES.values())
    solver = R1ProHeadsetSolver(
        PoseTargetIKTaskConfig(joint_names=tuple(task.joint_names), target_frames=frames, **params)
    )
    positions = {name: R1PRO_HOME_POSE[name.split("/")[-1]] for name in UPPER}
    j4, j6, j7 = (f"r1pro/right_arm_joint{n}" for n in (4, 6, 7))
    positions.update({j4: -0.2, j6: -0.8, j7: 0.5})

    def state(update: dict[str, float]) -> JointState:
        joints = {**positions, **update}
        return JointState(name=list(joints), position=list(joints.values()))

    # The right hand asks for a straight elbow 5 cm past reach, and 0.4 rad more J7 than allowed.
    targets = solver.frame_poses(state({j4: 0.0, j7: 0.9}), frames)
    right = pose_to_matrix(targets[frames[1]])
    shoulder = pose_to_matrix(
        solver.frame_poses(state({}), ("right_arm_link2",))["right_arm_link2"]
    )
    out = right[:3, 3] - shoulder[:3, 3]
    right[:3, 3] += 0.05 * out / np.linalg.norm(out)
    pose = matrix_to_pose(right)
    targets[frames[1]] = PoseStamped(position=pose.position, orientation=pose.orientation)
    for _ in range(300):
        command = solver.step(targets, state({}), 0.024)
        positions.update(zip(command.name, command.position, strict=True))
        assert positions[j4] <= -ELBOW_MARGIN
        lower, upper = wrist_range(positions[j6], right=True)
        assert lower <= positions[j7] <= upper
    assert positions[j7] == pytest.approx(wrist_range(positions[j6], right=True)[1], abs=0.01)


def test_headset_ik_moves_the_arms_only_through_the_spring_and_holds_them_when_a_grip_opens():
    configs = {
        cfg.name: cfg
        for cfg in shared_teleop_tasks(
            dict.fromkeys(UPPER, 1.0), arm_impedance=joylo_impedance_task(1.5, arm_driver=True)
        )
    }
    ik = control_task_registry.create(configs[R1PRO_VR_TASK_NAME].type, configs[R1PRO_VR_TASK_NAME])
    assert isinstance(ik, R1ProSpringTeleopIKTask)
    arm_spring = configs["leader_impedance"]
    spring = JointImpedanceTask(
        arm_spring.name,
        arm_spring.joint_names,
        arm_spring.priority,
        JointImpedanceTaskParams.model_validate(arm_spring.params),
    )
    ik.spring = spring
    base = configs[R1PRO_VR_TASK_NAME].params["robot_model"].base_link
    positions = {name: R1PRO_HOME_POSE[name.split("/")[-1]] for name in UPPER}

    def state(t: float) -> CoordinatorState:
        return CoordinatorState(joints=JointStateSnapshot(dict(positions)), t_now=t, dt=0.01)

    start = ik.current_frame_poses(state(0.0), list(R1PRO_VR_TARGET_FRAMES.values()))
    left = R1PRO_VR_TARGET_FRAMES["left"]
    grips = Buttons()
    grips.left_grip = grips.right_grip = True
    for tick in range(100):
        t = tick * 0.01
        ik.on_teleop_buttons(grips, t)
        for handler, frame in (
            (ik.on_left_cartesian_command, left),
            (ik.on_right_cartesian_command, R1PRO_VR_TARGET_FRAMES["right"]),
        ):
            pose = start[frame]
            x = pose.position.x + (0.05 if frame == left else 0.0)
            handler(
                PoseStamped(
                    ts=t,
                    frame_id=base,
                    position=[x, pose.position.y, pose.position.z],
                    orientation=pose.orientation,
                ),
                t,
            )
        assert ik.compute(state(t)) is None
        command = spring.compute(state(t))
        if command is not None:
            assert command.mode is ControlMode.MOTOR_COMMAND
            assert set(command.joint_names) == set(ARMS)
            positions.update(zip(command.joint_names, command.positions, strict=True))
    assert ik.current_frame_poses(state(t), [left])[left].position.x > start[left].position.x + 0.03

    # The grip opens while the left arm is still moving: it is measured 0.03 rad short of
    # its last target. The spring brakes it there and holds it, past its 0.4 s timeout.
    grips.right_grip = False
    ik.on_teleop_buttons(grips, t)
    positions["r1pro/left_arm_joint1"] -= 0.03
    released = dict(positions)
    for tick in range(1, 300):
        command = spring.compute(state(t + tick * 0.01))
        assert command is not None
        assert command.mode is ControlMode.MOTOR_COMMAND and set(command.joint_names) == set(ARMS)
        assert command.velocities is not None and max(map(abs, command.velocities)) <= 1.5 + 1e-9
    assert command.positions == pytest.approx([released[name] for name in command.joint_names])
    assert command.velocities == pytest.approx([0.0] * len(ARMS))


@pytest.mark.parametrize("side", ["left", "right"])
def test_hardware_ik_recovers_elbow_inside_connection_command_limits(side):
    coordinator = next(
        atom
        for atom in _solid(make_joylo_real(webxr=True)).active_blueprints
        if atom.name == "ControlCoordinator"
    )
    task = next(t for t in coordinator.kwargs["tasks"] if t.type == "teleop_ik")
    params = {k: v for k, v in task.params.items() if k not in ("bindings", "solver_type")}
    frames = tuple(R1PRO_VR_TARGET_FRAMES.values())
    solver = R1ProPinkPoseTargetSolver(
        PoseTargetIKTaskConfig(joint_names=tuple(task.joint_names), target_frames=frames, **params)
    )
    allowed = limits(R1ProConnectionConfig())
    positions = {name: R1PRO_HOME_POSE[name.split("/")[-1]] for name in UPPER}
    elbow = f"r1pro/{side}_arm_joint4"
    # The real trace: legal in the old IK model, outside the connection soft stop.
    positions[elbow] = -2.0740894625047934
    measured = JointState(name=list(positions), position=list(positions.values()))
    command = solver.step(solver.frame_poses(measured, frames), measured, 0.01)
    for name, value in zip(command.name, command.position, strict=True):
        bound = allowed[f"{name}/position"]
        assert bound.lo <= value <= bound.hi, name


@pytest.fixture
def calibrated_r1(mocker, tmp_path):
    blueprint = _solid(_webxr_blueprint()).active_blueprints[0]
    module = CalibratedArmTeleopModule(**blueprint.kwargs, calibration_directory=tmp_path)
    mocker.patch.object(ArmTeleopModule, "start")
    mocker.patch.object(module.robot_feedback, "subscribe", return_value=lambda: None)
    module.start()
    yield module
    module.dispose()


def test_repeated_calibrated_reach_and_return_keeps_elbows_bent_and_torso_fixed(calibrated_r1):
    module = calibrated_r1
    task = next(t for t in shared_teleop_tasks(dict.fromkeys(UPPER, 1.0)) if t.type == "teleop_ik")
    params = {k: v for k, v in task.params.items() if k not in ("bindings", "solver_type")}
    frames = tuple(module.config.target_frames.values())
    solver = R1ProPinkPoseTargetSolver(
        PoseTargetIKTaskConfig(joint_names=tuple(task.joint_names), target_frames=frames, **params)
    )
    positions = {n: R1PRO_HOME_POSE[n.split("/")[-1]] for n in UPPER}
    body = module._fk(module._body_chain, positions)
    initial_torso = [positions[n] for n in TORSO]
    neutral_biceps = []
    for x, z in ((0.3, -0.2), (0.75, 0), (0.4, -0.35), (0.3, -0.2)) * 3:
        targets = {}
        for side, y in (("left", 0.2), ("right", -0.2)):
            human = ArmAnchors(
                shoulder=(0, y, -0.2),
                neutral=CalibrationPose(position=(0.3, y, -0.4), orientation=(0, 0, 0, 1)),
                reach=CalibrationPose(position=(0.75, y, -0.2), orientation=(0, 0, 0, 1)),
            )
            mapped = map_arm(
                CalibrationPose(position=(x, y, z - 0.2), orientation=(0, 0, 0, 1)),
                human,
                module._calibration.geometry[side],
            )
            targets[module.config.target_frames[side]] = PoseStamped(
                position=(body[:3, :3] @ mapped.position + body[:3, 3]).tolist(),
                orientation=(
                    Rotation.from_matrix(body[:3, :3]) * Rotation.from_quat(mapped.orientation)
                )
                .as_quat()
                .tolist(),
            )
        for _ in range(400):
            command = solver.step(
                targets, JointState(name=list(positions), position=list(positions.values())), 0.01
            )
            assert not set(command.name) & set(TORSO)
            positions.update(zip(command.name, command.position, strict=True))
            for side in ("left", "right"):
                assert positions[f"r1pro/{side}_arm_joint4"] < 0.0
        actual = solver.frame_poses(
            JointState(name=list(positions), position=list(positions.values())), frames
        )
        for frame in frames:
            assert (
                np.linalg.norm(
                    np.subtract(actual[frame].position.to_list(), targets[frame].position.to_list())
                )
                < 0.01
            )
        assert [positions[n] for n in TORSO] == initial_torso
        if x == 0.3:
            biceps = [positions[f"r1pro/{s}_arm_joint3"] for s in ("left", "right")]
            neutral_biceps.append(biceps)
    assert np.max(np.abs(np.diff(neutral_biceps, axis=0))) < np.deg2rad(3)
