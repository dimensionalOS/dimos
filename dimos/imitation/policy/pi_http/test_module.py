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

from __future__ import annotations

import base64
from collections.abc import Iterator
from contextlib import ExitStack
import threading
import time
from typing import Any

import cv2
import numpy as np
import pytest
import pytest_mock

from dimos.control.tasks.trajectory_task.trajectory_task import (
    JOINT_TRAJECTORY_TASK_NAME,
    TrajectoryCancellationResult,
    TrajectoryCancellationStatus,
    TrajectoryExecutionResult,
    TrajectoryExecutionStatus,
)
from dimos.core.stream import Out, Transport
from dimos.core.transport_factory import rpc_backend
from dimos.imitation.policy.lerobot.module import PolicyControlSpec
from dimos.imitation.policy.pi_http.module import (
    GRIPPER_CLOSE_CMD_M,
    GRIPPER_OPEN_CMD_M,
    PiHttpPolicyConfig,
    PiHttpPolicyModule,
    encode_rgb_to_jpeg_b64,
)
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.utils.testing.waiting import wait_until

JOINTS = ["arm/joint1", "arm/joint2", "arm/gripper"]


@pytest.fixture
def policy_module(mocker: pytest_mock.MockerFixture) -> Iterator[tuple[PiHttpPolicyModule, Any]]:
    backend = rpc_backend()
    for method in ("start", "serve_module_rpc", "stop"):
        mocker.patch.object(backend, method)

    control = mocker.create_autospec(PolicyControlSpec, instance=True)
    control.list_tasks.return_value = [JOINT_TRAJECTORY_TASK_NAME]
    control.cancel_trajectory.return_value = TrajectoryCancellationResult(
        TrajectoryCancellationStatus.CANCELLED
    )

    with ExitStack() as stack:
        module = PiHttpPolicyModule(
            server_url="http://127.0.0.1:8765/",
            task="put the yellow cube on the blue cube",
            joint_names=JOINTS,
            fps=100.0,
            horizon=3,
            max_step_rad=0.05,
            joint_lower={"arm/joint1": -1.0, "arm/joint2": -1.0, "arm/gripper": 0.0},
            joint_upper={"arm/joint1": 1.0, "arm/joint2": 1.0, "arm/gripper": 0.07},
            auto_start=False,
        )
        stack.callback(module.stop)
        for port in module.inputs.values():
            source: Any = Out(type=port.type, name=port.name)
            transport = mocker.Mock(spec=Transport)

            def subscribe(
                callback: Any,
                _stream: Any,
                src: Any = source,
                tr: Any = transport,
            ) -> Any:
                unsubscribe = mocker.Mock(wraps=src.subscribe(callback))
                tr.subscribe.return_value = unsubscribe
                return unsubscribe

            transport.subscribe.side_effect = subscribe
            transport.publish.side_effect = source.publish
            port.transport = transport

        mocker.patch.object(module, "_control", control, create=True)
        yield module, control


def test_config_rejects_invalid_url_and_bounds() -> None:
    with pytest.raises(ValueError, match="server_url"):
        PiHttpPolicyConfig(server_url="   ", joint_names=JOINTS)
    with pytest.raises(ValueError, match="unknown joints"):
        PiHttpPolicyConfig(joint_names=JOINTS, joint_lower={"arm/joint9": -1.0})
    with pytest.raises(ValueError, match="exceeds"):
        PiHttpPolicyConfig(
            joint_names=JOINTS,
            joint_lower={"arm/joint1": 0.5},
            joint_upper={"arm/joint1": -0.5},
        )


def test_encode_rgb_to_jpeg_b64_resizes_and_preserves_rgb_channels() -> None:
    rgb = np.zeros((240, 320, 3), dtype=np.uint8)
    rgb[:, :, 0] = 220
    rgb[:, :, 2] = 30

    encoded = encode_rgb_to_jpeg_b64(rgb, width=640, height=480, quality=95)
    raw = np.frombuffer(base64.b64decode(encoded), dtype=np.uint8)
    decoded_bgr = cv2.imdecode(raw, cv2.IMREAD_COLOR)

    assert decoded_bgr is not None
    assert decoded_bgr.shape == (480, 640, 3)
    assert int(decoded_bgr[10, 10, 2]) > 200
    assert int(decoded_bgr[10, 10, 0]) < 50


def test_rollout_queries_pi_server_clamps_steps_and_maps_squeeze_gripper(
    policy_module: tuple[PiHttpPolicyModule, Any],
    mocker: pytest_mock.MockerFixture,
) -> None:
    module, control = policy_module
    submitted: list[JointTrajectory] = []
    accepted_event = threading.Event()

    def accept(trajectory: JointTrajectory) -> TrajectoryExecutionResult:
        submitted.append(trajectory)
        accepted_event.set()
        return TrajectoryExecutionResult(TrajectoryExecutionStatus.ACCEPTED)

    control.execute_trajectory.side_effect = accept

    session = mocker.MagicMock()
    health_resp = mocker.MagicMock()
    health_resp.json.return_value = {"status": "ok"}
    reset_resp = mocker.MagicMock()
    reset_resp.json.return_value = {"status": "ok"}
    infer_resp = mocker.MagicMock()
    infer_resp.json.return_value = {
        "infer_ms": 41.5,
        "actions": [
            [0.20, -0.02, 0.040],
            [0.50, -0.04, 0.050],
            [1.50, -0.06, 0.060],
        ],
    }
    session.get.return_value = health_resp
    session.post.side_effect = [reset_resp, infer_resp]
    mocker.patch("dimos.imitation.policy.pi_http.module.requests.Session", return_value=session)

    module.start()
    assert module.color_image.transport is not None
    assert module.coordinator_joint_state.transport is not None
    now = time.time()
    module.color_image.transport.publish(
        Image.from_numpy(np.zeros((480, 640, 3), dtype=np.uint8), format=ImageFormat.RGB, ts=now)
    )
    module.coordinator_joint_state.transport.publish(
        JointState(ts=now, name=JOINTS, position=[0.10, 0.0, 0.067])
    )

    module.start_rollout()
    assert accepted_event.wait(timeout=2.0)
    wait_until(lambda: module.rollout_status()["chunks_accepted"] >= 1, timeout=2.0)
    status = module.stop_rollout()

    assert status["chunks_accepted"] == 1
    assert status["last_infer_ms"] == pytest.approx(41.5)
    session.get.assert_called_once_with("http://127.0.0.1:8765/health", timeout=15.0)
    assert session.post.call_args_list[0].args == ("http://127.0.0.1:8765/reset",)
    infer_call = session.post.call_args_list[1]
    assert infer_call.args == ("http://127.0.0.1:8765/infer",)
    assert infer_call.kwargs["json"]["state"] == pytest.approx([0.10, 0.0, 0.067])
    assert infer_call.kwargs["json"]["task"] == "put the yellow cube on the blue cube"
    assert infer_call.kwargs["json"]["horizon"] == 3

    traj = submitted[0]
    assert traj.joint_names == JOINTS
    assert [pt.time_from_start for pt in traj.points] == pytest.approx([0.0, 0.01, 0.02, 0.03])
    assert traj.points[0].positions == pytest.approx([0.10, 0.0, 0.067], abs=1e-5)
    # Step 1: joint1 clamped from 0.10 + 0.05 = 0.15; gripper 0.040 <= 0.048 -> closed 0.020
    assert traj.points[1].positions == pytest.approx([0.15, -0.02, GRIPPER_CLOSE_CMD_M], abs=1e-5)
    # Step 2: joint1 clamped to 0.20; gripper 0.050 stays closed inside hysteresis band
    assert traj.points[2].positions == pytest.approx([0.20, -0.04, GRIPPER_CLOSE_CMD_M], abs=1e-5)
    # Step 3: joint1 clamped to 0.25; gripper 0.060 >= 0.052 -> open 0.068
    assert traj.points[3].positions == pytest.approx([0.25, -0.06, GRIPPER_OPEN_CMD_M], abs=1e-5)


def test_rollout_retries_after_start_state_mismatch(
    policy_module: tuple[PiHttpPolicyModule, Any],
    mocker: pytest_mock.MockerFixture,
) -> None:
    module, control = policy_module
    attempts = 0
    accepted = threading.Event()

    def execute(_trajectory: JointTrajectory) -> TrajectoryExecutionResult:
        nonlocal attempts
        attempts += 1
        if attempts == 1:
            assert module.coordinator_joint_state.transport is not None
            module.coordinator_joint_state.transport.publish(
                JointState(ts=time.time() + 0.01, name=JOINTS, position=[0.12, 0.0, 0.067])
            )
            return TrajectoryExecutionResult(
                TrajectoryExecutionStatus.START_STATE_MISMATCH, "mismatch"
            )
        accepted.set()
        return TrajectoryExecutionResult(TrajectoryExecutionStatus.ACCEPTED)

    control.execute_trajectory.side_effect = execute

    session = mocker.MagicMock()
    ok_resp = mocker.MagicMock()
    ok_resp.json.return_value = {"status": "ok"}
    infer_resp = mocker.MagicMock()
    infer_resp.json.return_value = {"actions": [[0.14, 0.0, 0.067]]}
    session.get.return_value = ok_resp
    session.post.side_effect = [ok_resp, infer_resp, infer_resp]
    mocker.patch("dimos.imitation.policy.pi_http.module.requests.Session", return_value=session)

    module.start()
    assert module.color_image.transport is not None
    assert module.coordinator_joint_state.transport is not None
    now = time.time()
    module.color_image.transport.publish(
        Image.from_numpy(np.zeros((480, 640, 3), dtype=np.uint8), format=ImageFormat.RGB, ts=now)
    )
    module.coordinator_joint_state.transport.publish(
        JointState(ts=now, name=JOINTS, position=[0.10, 0.0, 0.067])
    )

    module.start_rollout()
    assert accepted.wait(timeout=2.0)
    module.stop_rollout()

    assert attempts >= 2


def test_rollout_waits_for_coordinator_to_register_trajectory_task(
    policy_module: tuple[PiHttpPolicyModule, Any],
    mocker: pytest_mock.MockerFixture,
) -> None:
    module, control = policy_module
    control.list_tasks.side_effect = [[], [], [JOINT_TRAJECTORY_TASK_NAME]]
    accepted = threading.Event()

    def accept(_trajectory: JointTrajectory) -> TrajectoryExecutionResult:
        accepted.set()
        return TrajectoryExecutionResult(TrajectoryExecutionStatus.ACCEPTED)

    control.execute_trajectory.side_effect = accept

    session = mocker.MagicMock()
    ok_resp = mocker.MagicMock()
    ok_resp.json.return_value = {"status": "ok"}
    infer_resp = mocker.MagicMock()
    infer_resp.json.return_value = {"actions": [[0.12, 0.0, 0.067]]}
    session.get.return_value = ok_resp
    session.post.side_effect = [ok_resp, infer_resp]
    mocker.patch("dimos.imitation.policy.pi_http.module.requests.Session", return_value=session)

    module.start()
    assert module.color_image.transport is not None
    assert module.coordinator_joint_state.transport is not None
    now = time.time()
    module.color_image.transport.publish(
        Image.from_numpy(np.zeros((480, 640, 3), dtype=np.uint8), format=ImageFormat.RGB, ts=now)
    )
    module.coordinator_joint_state.transport.publish(
        JointState(ts=now, name=JOINTS, position=[0.10, 0.0, 0.067])
    )

    module.start_rollout()
    assert accepted.wait(timeout=2.0)
    module.stop_rollout()

    assert control.list_tasks.call_count >= 3
