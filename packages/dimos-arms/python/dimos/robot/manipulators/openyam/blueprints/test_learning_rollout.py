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

from typing import Any

import pytest

pytest.importorskip("dimos.registry.hardware", reason="dimos-hardware is not installed")
pytest.importorskip("dimos.registry.imitation", reason="dimos-imitation is not installed")
pytest.importorskip("dimos.registry.teleop", reason="dimos-teleop is not installed")

from dimos.control.coordinator import ControlCoordinator
from dimos.control.tasks.trajectory_task.trajectory_task import (
    JOINT_TRAJECTORY_TASK_NAME,
)
from dimos.core.coordination.blueprints import Blueprint
from dimos.hardware.sensors.camera.module import WebcamModule
from dimos.imitation.policy.lerobot.module import (
    LeRobotPolicyModule,
)
from dimos.manipulation.manipulation_module import ManipulationModule
from dimos.robot.manipulators.openyam.blueprints.learning_rollout import (
    build_openyam_rollout,
)
from dimos.teleop.webxr.extensions import ArmTeleopModule


def _module_kwargs(blueprint: Blueprint, module_type: type) -> dict[str, Any]:
    return next(
        atom.kwargs for atom in blueprint.blueprints if issubclass(atom.module, module_type)
    )


def test_default_rollout_is_quest_free() -> None:
    blueprint = build_openyam_rollout(checkpoint="checkpoint", task="pick up block").solidify()
    modules = [atom.module for atom in blueprint.active_blueprints]
    coordinator = _module_kwargs(blueprint, ControlCoordinator)
    policy = next(task for task in coordinator["tasks"] if task.name == JOINT_TRAJECTORY_TASK_NAME)

    assert ArmTeleopModule not in modules
    assert len(coordinator["tasks"]) == 1
    assert policy.type == "trajectory"
    assert policy.joint_names == [*[f"arm/yam_joint{i}" for i in range(1, 7)], "arm/joint7"]


def test_quest_rollout_adds_higher_priority_takeover() -> None:
    blueprint = build_openyam_rollout(
        checkpoint="checkpoint", task="pick up block", quest_control=True
    ).solidify()
    coordinator = _module_kwargs(blueprint, ControlCoordinator)
    policy = next(task for task in coordinator["tasks"] if task.name == JOINT_TRAJECTORY_TASK_NAME)
    teleop = next(task for task in coordinator["tasks"] if task.name == "teleop_openyam")
    trajectory = next(
        task for task in coordinator["tasks"] if task.name == JOINT_TRAJECTORY_TASK_NAME
    )

    assert policy.type == "trajectory"
    assert policy.joint_names == [*[f"arm/yam_joint{i}" for i in range(1, 7)], "arm/joint7"]
    assert sum(task.type == "trajectory" for task in coordinator["tasks"]) == 1
    assert trajectory is policy
    assert trajectory.priority < teleop.priority
    assert all(
        task.priority > trajectory.priority
        for task in coordinator["tasks"]
        if task.type == "gripper"
    )
    assert ManipulationModule in [atom.module for atom in blueprint.active_blueprints]


def test_rollout_uses_the_shared_learning_profile() -> None:
    blueprint = build_openyam_rollout(
        checkpoint="checkpoint", task="pick up block", camera_device="/dev/camera", device="cuda"
    ).solidify()
    policy = _module_kwargs(blueprint, LeRobotPolicyModule)
    camera = _module_kwargs(blueprint, WebcamModule)

    assert policy["policy_path"] == "checkpoint"
    assert policy["task"] == "pick up block"
    assert policy["device"] == "cuda"
    assert policy["fps"] == 30.0
    assert policy["joint_names"] == [*[f"arm/yam_joint{i}" for i in range(1, 7)], "arm/joint7"]
    assert camera["hardware"].fps == 30.0
    assert camera["hardware"].width == 640
    assert camera["hardware"].height == 480
    assert camera["hardware"].camera_index == "/dev/camera"
