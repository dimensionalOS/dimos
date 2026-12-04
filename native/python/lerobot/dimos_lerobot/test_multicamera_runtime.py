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

from collections.abc import Iterator
import time
from typing import Any

from dimos_lerobot import multicamera_runtime, runtime as policy_runtime
from dimos_lerobot.multicamera_runtime import DualOpenYamLeRobotPolicyRuntime
from dimos_lerobot.test_runtime import FakeActionStats, FakeFeature, FakePipeline
from lerobot.configs.policies import PreTrainedConfig
import numpy as np
from numpy.typing import NDArray
import pytest
import pytest_mock
import torch
from torch import Tensor

from dimos.control.tasks.trajectory_task.trajectory_task import (
    TrajectoryCancellationResult,
    TrajectoryCancellationStatus,
    TrajectoryExecutionResult,
    TrajectoryExecutionStatus,
)
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.protocol.rpc.pubsubrpc import LCMRPC
from dimos.robot.manipulators.dual_openyam.policy import DUAL_OPENYAM_POLICY_CAMERAS
from dimos.utils.testing.waiting import wait_until

JOINTS = [f"arm/joint{i}" for i in range(1, 5)]
CAMERAS = DUAL_OPENYAM_POLICY_CAMERAS


class FakeConfig:
    def __init__(self, images: tuple[str, ...]) -> None:
        self.type = "fake_policy"
        self.device: str | None = "cpu"
        self.use_amp = False
        self.chunk_size = 3
        self.n_action_steps = 2
        self.temporal_ensemble_coeff: float | None = None
        self.input_features = {
            **{f"observation.images.{name}": FakeFeature((3, 4, 5)) for name in images},
            "observation.state": FakeFeature((len(JOINTS),)),
        }
        self.output_features = {"action": FakeFeature((len(JOINTS),))}


class FakePolicy:
    def __init__(self) -> None:
        self.batch: dict[str, object] | None = None
        self.chunk = torch.arange(3 * len(JOINTS), dtype=torch.float32).reshape(1, 3, -1) / 10

    def reset(self) -> None:
        pass

    def predict_action_chunk(self, batch: dict[str, object]) -> Tensor:
        self.batch = dict(batch)
        return self.chunk


Built = tuple[DualOpenYamLeRobotPolicyRuntime, Any, FakePolicy]


@pytest.fixture
def build(mocker: pytest_mock.MockerFixture) -> Iterator[Any]:
    mocker.patch("dimos.core.module.get_loop", return_value=(mocker.MagicMock(), None))
    for name in ("__init__", "serve_module_rpc", "start", "stop"):
        mocker.patch.object(LCMRPC, name, return_value=None)
    built: list[DualOpenYamLeRobotPolicyRuntime] = []

    def _build(images: tuple[str, ...] = CAMERAS) -> Built:
        policy = FakePolicy()
        policy_class = mocker.MagicMock()
        policy_class.from_pretrained.return_value = policy
        mocker.patch.object(PreTrainedConfig, "from_pretrained", return_value=FakeConfig(images))
        mocker.patch.object(policy_runtime, "get_policy_class", return_value=policy_class)
        mocker.patch.object(policy_runtime, "register_third_party_plugins")
        mocker.patch.object(
            policy_runtime,
            "make_pre_post_processors",
            return_value=(
                FakePipeline(),
                FakePipeline([FakeActionStats([-100.0] * len(JOINTS), [100.0] * len(JOINTS))]),
            ),
        )

        def prepare(
            observation: dict[str, NDArray[Any]], _device: torch.device, **_kwargs: str
        ) -> dict[str, object]:
            return {name: torch.from_numpy(value) for name, value in observation.items()}

        mocker.patch.object(
            multicamera_runtime, "prepare_observation_for_inference", side_effect=prepare
        )
        module = DualOpenYamLeRobotPolicyRuntime(
            _isolated_python_runtime=True,
            policy_path="checkpoint/default",
            task="fold the towel",
            joint_names=JOINTS,
            fps=50.0,
            image_width=5,
            image_height=4,
        )
        control = mocker.MagicMock()
        control.execute_trajectory.return_value = TrajectoryExecutionResult(
            TrajectoryExecutionStatus.ACCEPTED
        )
        control.cancel_trajectory.return_value = TrajectoryCancellationResult(
            TrajectoryCancellationStatus.ALREADY_STOPPED
        )
        control.list_tasks.return_value = ["joint_trajectory"]
        mocker.patch.object(module, "_control", control, create=True)
        built.append(module)
        return module, control, policy

    yield _build
    for module in built:
        module.stop()


def _frame(value: int) -> NDArray[np.uint8]:
    return np.full((4, 5, 3), value, dtype=np.uint8)


def _observe(
    module: DualOpenYamLeRobotPolicyRuntime,
    cameras: tuple[str, ...] = CAMERAS,
    *,
    image_age: float = 0.0,
) -> None:
    now = time.time()
    for index, camera in enumerate(cameras):
        module._on_camera_image(
            camera, Image(data=_frame(10 * (index + 1)), format=ImageFormat.RGB, ts=now - image_age)
        )
    module._on_joint_state(JointState(ts=now, name=JOINTS, position=[0.1, 0.2, 0.3, 0.4]))


def test_each_camera_reaches_its_own_policy_feature(build: Any) -> None:
    module, control, policy = build()
    _observe(module)

    status = module.preflight_rollout()
    assert (status["policy_ready"], status["observations_ready"], status["last_error"]) == (
        True,
        True,
        None,
    )
    assert module.start_rollout()["active"] is True
    wait_until(lambda: control.execute_trajectory.call_count >= 1, timeout=1.0)
    module.stop_rollout()

    assert policy.batch is not None
    for index, camera in enumerate(CAMERAS):
        image = policy.batch[f"observation.images.{camera}"]
        assert isinstance(image, Tensor)
        np.testing.assert_array_equal(image.numpy(), _frame(10 * (index + 1)))
    trajectory = control.execute_trajectory.call_args_list[0].args[0]
    assert trajectory.joint_names == JOINTS
    np.testing.assert_allclose(trajectory.points[0].positions, [0.1, 0.2, 0.3, 0.4])
    np.testing.assert_allclose(trajectory.points[1].positions, policy.chunk[0, 0].numpy())


def test_a_missing_camera_blocks_preflight(build: Any) -> None:
    module, control, _policy = build()
    _observe(module, CAMERAS[:2])

    status = module.preflight_rollout()

    assert status["policy_ready"] is False
    assert status["last_error"] == f"no {CAMERAS[2]} camera image has been received"
    assert module.start_rollout()["active"] is False
    control.execute_trajectory.assert_not_called()


def test_a_stale_camera_blocks_preflight(build: Any) -> None:
    module, _control, _policy = build()
    _observe(module, image_age=5.0)

    error = module.preflight_rollout()["last_error"]

    assert error is not None and "camera image is stale" in error


def test_a_single_camera_checkpoint_is_refused(build: Any) -> None:
    module, control, _policy = build(images=("wrist",))
    _observe(module)

    status = module.preflight_rollout()

    assert status["policy_ready"] is False
    assert status["last_error"] is not None
    assert "incompatible with the dual OpenYAM runtime" in status["last_error"]
    control.execute_trajectory.assert_not_called()
