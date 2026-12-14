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

from collections.abc import Iterator
import importlib.util
from pathlib import Path
from typing import Literal
from unittest.mock import MagicMock, PropertyMock

import numpy as np
from numpy.typing import NDArray
import pytest
from pytest_mock import MockerFixture
from scipy.spatial.transform import Rotation

if importlib.util.find_spec("holosoma_inference") is None:
    pytest.skip("Requires dimos[holosoma]", allow_module_level=True)
pytest.importorskip("onnx")

from dimos.control._control_test_helpers import LocalTransport
from dimos.control.contract.limits import PD_INTERFACES
from dimos.control.coordinator import TaskConfig
from dimos.control.holosoma.models import model_path
from dimos.control.holosoma.policy import JOINT_NAMES, Tracker
from dimos.control.holosoma.test_policy import tracker as tracker
from dimos.control.tasks.g1_holosoma_task.g1_holosoma_task import G1HolosomaTask
from dimos.control.tick_loop import TickLoop
from dimos.hardware.end_effectors.unitree.dex1.base import Dex1Config
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.robot.unitree.g1._test_reference_helpers import (
    learned_planner as learned_planner,
)
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import G1WholeBodyConnectionConfig
from dimos.robot.unitree.g1.whole_body_coordinator import G1Dex1MotorCoordinator, G1MotorCoordinator

CoordinatorFixture = tuple[
    G1MotorCoordinator, list[MotorCommandArray], MagicMock, Tracker, NDArray[np.float64]
]


def feedback(
    c: G1MotorCoordinator,
    q: NDArray[np.float64],
    *,
    stamp: float = 1.0,
    root: bool = True,
    yaw: float = 0.0,
    position: tuple[float, float, float] = (2, 3, 0.8),
    speed: float = 1.0,
) -> None:
    c.g1_joint_state.transport.publish(
        JointState(ts=stamp, name=G1_JOINT_NAMES, position=q.tolist(), velocity=[0.0] * 29)
    )
    c.g1_imu.transport.publish(Imu(ts=stamp, frame_id="pelvis"))
    if isinstance(c, G1Dex1MotorCoordinator):
        for side in ("left", "right"):
            getattr(c, f"{side}_dex1_joint_state").transport.publish(
                JointState(
                    ts=stamp,
                    name=[f"{side}_dex1/finger_1", f"{side}_dex1/finger_2"],
                    position=[0.02, 0.02],
                    velocity=[0.0, 0.0],
                )
            )
    if root:
        task = c.get_task("holosoma")
        assert isinstance(task, G1HolosomaTask)
        c.g1_odom.transport.publish(
            Odometry(
                ts=stamp,
                frame_id=task.config.root_frame,
                child_frame_id="pelvis",
                pose=Pose(position=position, orientation=Rotation.from_euler("z", yaw).as_quat()),
                twist=Twist(linear=[speed, 0, 0]),
            )
        )


@pytest.fixture
def coordinator(
    tracker: Tracker,
    mocker: MockerFixture,
    tmp_path: Path,
    request: pytest.FixtureRequest,
    learned_planner: MagicMock,
) -> Iterator[CoordinatorFixture]:
    overrides = dict(getattr(request, "param", {}))
    initial_root = overrides.pop("initial_root", True)
    initial_yaw = overrides.pop("initial_yaw", 0.0)
    grippers = overrides.pop("with_grippers", False)
    clock = mocker.patch("time.perf_counter", return_value=10.0)
    mocker.patch("time.monotonic", side_effect=lambda: clock.return_value)
    mocker.patch.object(TickLoop, "start")
    mocker.patch.object(TickLoop, "is_running", new_callable=PropertyMock, return_value=True)
    module = "dimos.control.tasks.g1_holosoma_task.g1_holosoma_task"
    if overrides.pop("real_checkpoint", False):
        if not model_path(tracker.variant).is_file():
            pytest.skip("Install the GlobalMocap checkpoint to run native commissioning")
    else:
        mocker.patch(f"{module}.setup_models")
        mocker.patch(f"{module}.Tracker", return_value=tracker)
    coordinator_type = G1Dex1MotorCoordinator if grippers else G1MotorCoordinator
    hands: tuple[Literal["left", "right"], ...] = ("left", "right")
    c = coordinator_type(
        tick_rate=50,
        connections=[
            G1WholeBodyConnectionConfig(joint_commands={n: PD_INTERFACES for n in G1_JOINT_NAMES}),
            *([Dex1Config(side=side, source=f"{side}_dex1") for side in hands] if grippers else []),
        ],
        tasks=[
            TaskConfig(
                name="holosoma",
                type="g1_holosoma",
                joint_names=G1_JOINT_NAMES,
                auto_start=True,
                params={
                    "simulation": True,
                    "variant": tracker.variant,
                    "auto_arm": True,
                    "auto_dry_run": False,
                    "default_ramp_seconds": 0.0,
                    "motion_directory": tmp_path,
                    "root_frame": "episode",
                    "pelvis_frame": "pelvis",
                    **({"gripper_sources": ("left_dex1", "right_dex1")} if grippers else {}),
                    **overrides,
                },
            )
        ],
    )
    for port in [*c.inputs, *c.outputs]:
        c.set_transport(port, LocalTransport())
    sent: list[MotorCommandArray] = []
    unsubscribe = c.g1_motor_command.subscribe(sent.append)
    try:
        c.start()
        task = c.get_task("holosoma")
        assert isinstance(task, G1HolosomaTask) and task.tracker is not None
        tracker = task.tracker
        order = [tracker.contract.dof_names.index(name) for name in JOINT_NAMES]
        q = np.asarray(tracker.contract.default_joint_pos)[order]
        feedback(
            c,
            q,
            root=initial_root,
            yaw=initial_yaw,
            speed=0.0 if overrides.get("commissioning") else 1.0,
        )
        assert c._tick_loop is not None
        c._tick_loop._tick()
        yield c, sent, clock, tracker, q
    finally:
        unsubscribe()
        c.stop()
