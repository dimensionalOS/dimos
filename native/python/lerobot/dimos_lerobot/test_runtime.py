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

"""Behavior tests for the isolated LeRobot runtime."""

from collections.abc import Callable, Iterator
from threading import Event, Thread
import time
from typing import Any, Protocol

from dimos_lerobot import runtime as policy_runtime
from dimos_lerobot.runtime import LeRobotPolicyRuntime
from lerobot.configs.policies import PreTrainedConfig
import numpy as np
from numpy.typing import NDArray
import pytest
import pytest_mock
import torch
from torch import Tensor

from dimos.control.coordinator import ControlCoordinator
from dimos.control.tasks.trajectory_task.trajectory_task import (
    JointTrajectoryTask,
    JointTrajectoryTaskConfig,
    TrajectoryCancellationResult,
    TrajectoryCancellationStatus,
    TrajectoryExecutionResult,
    TrajectoryExecutionStatus,
)
from dimos.imitation.policy.lerobot.guard import ChainLink, ChunkGuardConfig
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.protocol.rpc.pubsubrpc import LCMRPC
from dimos.teleop.webxr.controller_types import Buttons
from dimos.utils.testing.waiting import wait_until

JOINTS = [f"test_arm/joint{i}" for i in range(1, 5)]


class FakeFeature:
    def __init__(self, shape: tuple[int, ...]) -> None:
        self.shape = shape


class FakeUpstreamConfig:
    def __init__(self, joint_count: int, n_action_steps: int) -> None:
        self.type = "fake_policy"
        self.device: str | None = "cpu"
        self.use_amp = False
        self.chunk_size = 3
        self.n_action_steps: int | None = n_action_steps
        self.temporal_ensemble_coeff: float | None = None
        self.input_features = {
            "observation.images.wrist": FakeFeature((3, 4, 5)),
            "observation.state": FakeFeature((joint_count,)),
        }
        self.output_features = {"action": FakeFeature((joint_count,))}


class FakePipeline:
    def __init__(self, steps: list[object] | None = None) -> None:
        self.calls: list[object] = []
        self.reset_count = 0
        self.steps = steps or []

    def __call__(self, value: object) -> object:
        self.calls.append(value)
        return value

    def reset(self) -> None:
        self.reset_count += 1


class FakeActionStats:
    def __init__(self, lower: list[float], upper: list[float]) -> None:
        self._state = {
            "action.min": torch.tensor(lower),
            "action.max": torch.tensor(upper),
        }

    def state_dict(self) -> dict[str, Tensor]:
        return self._state


class FakePolicy:
    def __init__(
        self,
        action_chunk: NDArray[np.float32],
        n_action_steps: int = 2,
        *,
        action_lower: list[float] | None = None,
        action_upper: list[float] | None = None,
    ) -> None:
        self.action_chunk = torch.from_numpy(action_chunk).unsqueeze(0)
        self.called = Event()
        self.reset_count = 0
        self.batch: dict[str, object] | None = None
        self.upstream_config = FakeUpstreamConfig(len(JOINTS), n_action_steps)
        self.preprocessor = FakePipeline()
        self.postprocessor = FakePipeline(
            [
                FakeActionStats(
                    action_lower or [-100.0] * len(JOINTS),
                    action_upper or [100.0] * len(JOINTS),
                )
            ]
        )
        self.config_load_count = 0

    def reset(self) -> None:
        self.reset_count += 1

    def predict_action_chunk(self, batch: dict[str, object]) -> Tensor:
        self.batch = dict(batch)
        self.called.set()
        return self.action_chunk


class RuntimeFactory(Protocol):
    def __call__(
        self,
        policy: FakePolicy,
        *,
        device: str | None = None,
        guard: ChunkGuardConfig | None = None,
    ) -> tuple[LeRobotPolicyRuntime, Any]: ...


@pytest.fixture
def make_runtime(mocker: pytest_mock.MockerFixture) -> Iterator[RuntimeFactory]:
    mocker.patch("dimos.core.module.get_loop", return_value=(mocker.MagicMock(), None))
    mocker.patch.object(LCMRPC, "__init__", return_value=None)
    mocker.patch.object(LCMRPC, "serve_module_rpc", return_value=None)
    mocker.patch.object(LCMRPC, "start", return_value=None)
    mocker.patch.object(LCMRPC, "stop", return_value=None)
    built: list[LeRobotPolicyRuntime] = []

    def _make(
        policy: FakePolicy,
        *,
        device: str | None = None,
        guard: ChunkGuardConfig | None = None,
    ) -> tuple[LeRobotPolicyRuntime, Any]:
        def load_config(_path: str) -> FakeUpstreamConfig:
            policy.config_load_count += 1
            return policy.upstream_config

        policy_class = mocker.MagicMock()
        policy_class.from_pretrained.return_value = policy
        mocker.patch.object(PreTrainedConfig, "from_pretrained", side_effect=load_config)
        mocker.patch.object(policy_runtime, "get_policy_class", return_value=policy_class)
        mocker.patch.object(
            policy_runtime,
            "make_pre_post_processors",
            return_value=(policy.preprocessor, policy.postprocessor),
        )

        def prepare_observation(
            observation: dict[str, NDArray[np.uint8] | NDArray[np.float32]],
            _device: torch.device,
            *,
            task: str,
            robot_type: str,
        ) -> dict[str, object]:
            return {
                **{
                    name: torch.from_numpy(value).unsqueeze(0)
                    for name, value in observation.items()
                },
                "task": task,
                "robot_type": robot_type,
            }

        mocker.patch.object(
            policy_runtime,
            "prepare_observation_for_inference",
            side_effect=prepare_observation,
        )
        mocker.patch.object(policy_runtime, "register_third_party_plugins")

        module = LeRobotPolicyRuntime(
            _isolated_python_runtime=True,
            policy_path="checkpoint/default",
            task="pick up the test object",
            device=device,
            joint_names=JOINTS,
            fps=50.0,
            robot_type="test_arm",
            image_width=5,
            image_height=4,
            guard=guard,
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
        return module, control

    yield _make
    for module in built:
        module.stop()


def _action_chunk(steps: int = 3) -> NDArray[np.float32]:
    return np.arange(steps * len(JOINTS), dtype=np.float32).reshape(
        steps, len(JOINTS)
    ) / np.float32(10)


def _provide_observation(
    module: LeRobotPolicyRuntime,
    *,
    positions: list[float] | None = None,
    ts: float | None = None,
) -> tuple[NDArray[np.uint8], list[float], float]:
    rgb = np.zeros((4, 5, 3), dtype=np.uint8)
    rgb[..., 0] = 10
    rgb[..., 1] = 20
    rgb[..., 2] = 30
    values = positions or [float(i) / 10 for i in range(len(JOINTS))]
    timestamp = time.time() if ts is None else ts
    module._on_color_image(Image(data=rgb, format=ImageFormat.RGB, ts=timestamp))
    module._on_joint_state(JointState(ts=timestamp, name=JOINTS, position=values))
    return rgb, values, timestamp


def _preflight(module: LeRobotPolicyRuntime) -> None:
    status = module.preflight_rollout()
    assert status["policy_ready"] is True
    assert status["observations_ready"] is True
    assert status["last_error"] is None


def test_policy_predicts_and_executes_one_native_joint_chunk(make_runtime: RuntimeFactory) -> None:
    actions = _action_chunk()
    policy = FakePolicy(actions, n_action_steps=2)
    module, control = make_runtime(policy)
    rgb, positions, _ts = _provide_observation(module)

    _preflight(module)
    assert module.start_rollout()["active"] is True
    wait_until(lambda: control.execute_trajectory.call_count >= 1, timeout=1.0)
    module.stop_rollout()

    call = control.execute_trajectory.call_args_list[0]
    trajectory = call.args[0]
    assert call.kwargs == {}
    assert trajectory.joint_names == JOINTS
    assert [point.time_from_start for point in trajectory.points] == [0.0, 0.02, 0.04]
    np.testing.assert_allclose(trajectory.points[0].positions, positions)
    np.testing.assert_allclose(trajectory.points[1].positions, actions[0])
    np.testing.assert_allclose(trajectory.points[2].positions, actions[1])
    assert policy.batch is not None
    assert policy.batch["task"] == "pick up the test object"
    image = policy.batch["observation.images.wrist"]
    assert isinstance(image, Tensor)
    np.testing.assert_array_equal(image.squeeze(0).numpy(), rgb)
    assert policy.postprocessor.calls
    assert module.rollout_status()["chunks_accepted"] >= 1


def test_policy_actions_are_clipped_to_checkpoint_range(make_runtime: RuntimeFactory) -> None:
    actions = np.zeros((3, len(JOINTS)), dtype=np.float32)
    actions[:, -1] = 1.016
    policy = FakePolicy(
        actions,
        n_action_steps=2,
        action_lower=[-10.0, -10.0, -10.0, 0.0],
        action_upper=[10.0, 10.0, 10.0, 1.0],
    )
    module, control = make_runtime(policy)
    _provide_observation(module)

    _preflight(module)
    module.start_rollout()
    wait_until(lambda: control.execute_trajectory.call_count >= 1, timeout=1.0)
    module.stop_rollout()

    trajectory = control.execute_trajectory.call_args_list[0].args[0]
    assert [point.positions[-1] for point in trajectory.points[1:]] == [1.0, 1.0]


def test_next_chunk_uses_latest_joint_observation(make_runtime: RuntimeFactory) -> None:
    policy = FakePolicy(_action_chunk(), n_action_steps=1)
    module, control = make_runtime(policy)
    first_submitted = Event()
    release_first = Event()

    def execute_trajectory(*_args: object, **_kwargs: object) -> TrajectoryExecutionResult:
        if not first_submitted.is_set():
            first_submitted.set()
            assert release_first.wait(timeout=1.0)
        return TrajectoryExecutionResult(TrajectoryExecutionStatus.ACCEPTED)

    control.execute_trajectory.side_effect = execute_trajectory
    _provide_observation(module, positions=[0.0] * len(JOINTS))
    _preflight(module)
    module.start_rollout()
    assert first_submitted.wait(timeout=1.0)

    latest = [0.4, 0.3, 0.2, 0.1]
    _provide_observation(module, positions=latest)
    release_first.set()
    wait_until(lambda: control.execute_trajectory.call_count >= 2, timeout=1.0)
    module.stop_rollout()

    second = control.execute_trajectory.call_args_list[1].args[0]
    np.testing.assert_allclose(second.points[0].positions, latest)


def test_start_mismatch_waits_for_new_joint_state_before_retry(
    make_runtime: RuntimeFactory,
) -> None:
    policy = FakePolicy(_action_chunk(), n_action_steps=1)
    module, control = make_runtime(policy)
    _provide_observation(module)

    def execute_trajectory(*_args: object, **_kwargs: object) -> TrajectoryExecutionResult:
        status = (
            TrajectoryExecutionStatus.START_STATE_MISMATCH
            if control.execute_trajectory.call_count == 1
            else TrajectoryExecutionStatus.ACCEPTED
        )
        return TrajectoryExecutionResult(status)

    control.execute_trajectory.side_effect = execute_trajectory
    _preflight(module)
    module.start_rollout()
    wait_until(lambda: control.execute_trajectory.call_count == 1, timeout=1.0)

    _provide_observation(module, positions=[0.2] * len(JOINTS), ts=time.time() + 0.01)
    wait_until(lambda: control.execute_trajectory.call_count >= 2, timeout=1.0)
    module.stop_rollout()

    assert module.rollout_status()["last_error"] is None


def test_a_press_stops_worker_before_cancelling_its_trajectory(
    make_runtime: RuntimeFactory,
) -> None:
    policy = FakePolicy(_action_chunk(), n_action_steps=2)
    module, control = make_runtime(policy)
    _provide_observation(module)
    _preflight(module)
    execute_started = Event()
    release_execute = Event()
    stop_finished = Event()

    def execute_trajectory(*_args: object, **_kwargs: object) -> TrajectoryExecutionResult:
        execute_started.set()
        assert release_execute.wait(timeout=1.0)
        return TrajectoryExecutionResult(TrajectoryExecutionStatus.ACCEPTED)

    control.execute_trajectory.side_effect = execute_trajectory
    pressed = Buttons()
    pressed.right_primary = True

    def stop_from_button() -> None:
        module._on_button_pressed(pressed)
        stop_finished.set()

    module._on_button_pressed(pressed)
    assert execute_started.wait(timeout=1.0)
    stop_thread = Thread(target=stop_from_button)
    stop_thread.start()
    try:
        assert module._stop_event.wait(timeout=1.0)
        assert module.rollout_status()["active"] is True
        control.cancel_trajectory.assert_not_called()
    finally:
        release_execute.set()
        stop_thread.join(timeout=1.0)

    assert stop_finished.is_set()
    assert control.execute_trajectory.call_count == 1
    control.cancel_trajectory.assert_called_with()


def test_uncertain_cancellation_is_reported(make_runtime: RuntimeFactory) -> None:
    policy = FakePolicy(_action_chunk(), n_action_steps=1)
    module, control = make_runtime(policy)
    _provide_observation(module)
    _preflight(module)
    control.cancel_trajectory.return_value = TrajectoryCancellationResult(
        TrajectoryCancellationStatus.UNCERTAIN,
        "coordinator did not confirm cancellation",
    )

    module.start_rollout()
    wait_until(lambda: control.execute_trajectory.call_count >= 1, timeout=1.0)
    status = module.stop_rollout()

    assert status["active"] is False
    assert status["last_error"] == "coordinator did not confirm cancellation"


def test_stop_waits_for_delayed_submission_then_cancels_it(
    make_runtime: RuntimeFactory, mocker: pytest_mock.MockerFixture
) -> None:
    policy = FakePolicy(_action_chunk(), n_action_steps=1)
    module, control = make_runtime(policy)
    coordinator = ControlCoordinator(publish_joint_state=False)
    task = JointTrajectoryTask(JointTrajectoryTaskConfig(joint_names=tuple(JOINTS)))
    coordinator.add_task(task, task_type="trajectory")
    reading = Event()
    release = Event()
    results: list[TrajectoryExecutionResult] = []
    _, positions, _ = _provide_observation(module)

    def delayed_positions() -> dict[str, float]:
        reading.set()
        assert release.wait(timeout=2.0)
        return dict(zip(JOINTS, positions, strict=True))

    def execute_trajectory(*args: Any, **kwargs: Any) -> TrajectoryExecutionResult:
        result = coordinator.execute_trajectory(*args, **kwargs)
        results.append(result)
        return result

    mocker.patch.object(coordinator, "get_joint_positions", side_effect=delayed_positions)
    mocker.patch.object(policy_runtime, "DEFAULT_THREAD_JOIN_TIMEOUT", 0.0)
    control.execute_trajectory.side_effect = execute_trajectory
    control.cancel_trajectory.side_effect = coordinator.cancel_trajectory
    _preflight(module)
    stopping, stopped = Event(), Event()

    def stop() -> None:
        stopping.set()
        module.stop_rollout()
        stopped.set()

    stopper = Thread(target=stop)
    try:
        module.start_rollout()
        assert reading.wait(timeout=2.0)
        stopper.start()
        assert stopping.wait(timeout=2.0)
        assert module._stop_event.wait(timeout=2.0)
        assert not stopped.wait(timeout=0.05)
    finally:
        release.set()
        if stopper.ident is not None:
            stopper.join(timeout=2.0)
        if module._thread is not None:
            module._thread.join(timeout=2.0)
        coordinator.stop()

    assert stopped.is_set()
    assert results[0].status is TrajectoryExecutionStatus.ACCEPTED
    assert not task.is_active()
    assert "did not stop" in (module.rollout_status()["last_error"] or "")


@pytest.mark.parametrize(
    ("actions", "message"),
    [
        (np.zeros((3, len(JOINTS) - 1), dtype=np.float32), "action width"),
        (np.full((3, len(JOINTS)), np.nan, dtype=np.float32), "non-finite joint targets"),
    ],
)
def test_invalid_action_chunk_cancels_and_latches_rollout_off(
    make_runtime: RuntimeFactory,
    actions: NDArray[np.float32],
    message: str,
) -> None:
    policy = FakePolicy(actions)
    module, control = make_runtime(policy)
    _provide_observation(module)

    _preflight(module)
    module.start_rollout()

    wait_until(lambda: module.rollout_status()["active"] is False, timeout=1.0)
    assert message in (module.rollout_status()["last_error"] or "")
    control.cancel_trajectory.assert_called_with()


def test_trajectory_rejection_cancels_and_latches_rollout_off(
    make_runtime: RuntimeFactory,
) -> None:
    policy = FakePolicy(_action_chunk())
    module, control = make_runtime(policy)
    _provide_observation(module)
    control.execute_trajectory.return_value = TrajectoryExecutionResult(
        TrajectoryExecutionStatus.INVALID_TRAJECTORY,
        "outside hardware limits",
    )

    _preflight(module)
    module.start_rollout()

    wait_until(lambda: module.rollout_status()["active"] is False, timeout=1.0)
    assert module.rollout_status()["last_error"] == "outside hardware limits"
    control.cancel_trajectory.assert_called_with()


@pytest.mark.parametrize(
    ("configure", "message"),
    [
        (lambda config: setattr(config, "n_action_steps", None), "positive int"),
        (lambda config: setattr(config, "n_action_steps", 0), "positive int"),
        (
            lambda config: setattr(config, "temporal_ensemble_coeff", 0.01),
            "temporal ensembling",
        ),
        (
            lambda config: setattr(
                config.input_features["observation.images.wrist"],
                "shape",
                (3, 8, 8),
            ),
            "Policy image shape",
        ),
    ],
)
def test_incompatible_chunk_contract_is_rejected(
    make_runtime: RuntimeFactory,
    configure: Callable[[FakeUpstreamConfig], None],
    message: str,
) -> None:
    policy = FakePolicy(_action_chunk())
    configure(policy.upstream_config)
    module, control = make_runtime(policy)
    _provide_observation(module)

    status = module.preflight_rollout()

    assert status["active"] is False
    assert status["policy_ready"] is False
    assert message in (status["last_error"] or "")
    control.execute_trajectory.assert_not_called()


def test_policy_refuses_to_load_without_live_observations(make_runtime: RuntimeFactory) -> None:
    policy = FakePolicy(_action_chunk())
    module, control = make_runtime(policy)

    result = module.preflight_rollout()

    assert result["active"] is False
    assert "no camera image" in (result["last_error"] or "")
    assert policy.config_load_count == 0
    control.execute_trajectory.assert_not_called()


def test_policy_refuses_stale_observations(make_runtime: RuntimeFactory) -> None:
    policy = FakePolicy(_action_chunk())
    module, control = make_runtime(policy)
    _provide_observation(module, ts=time.time() - module.config.max_observation_age_s - 1.0)

    result = module.preflight_rollout()

    assert result["active"] is False
    assert "camera image is stale" in (result["last_error"] or "")
    assert policy.config_load_count == 0
    control.execute_trajectory.assert_not_called()


def test_checkpoint_loads_on_demand_and_is_cached(make_runtime: RuntimeFactory) -> None:
    policy = FakePolicy(_action_chunk())
    module, control = make_runtime(policy)
    _provide_observation(module)

    _preflight(module)
    module.start_rollout()
    wait_until(lambda: control.execute_trajectory.call_count >= 1, timeout=1.0)
    module.stop_rollout()
    control.execute_trajectory.reset_mock()
    module.start_rollout()
    wait_until(lambda: control.execute_trajectory.call_count >= 1, timeout=1.0)
    module.stop_rollout()

    assert policy.config_load_count == 1


def test_start_requires_a_successful_preflight(make_runtime: RuntimeFactory) -> None:
    policy = FakePolicy(_action_chunk())
    module, control = make_runtime(policy)
    _provide_observation(module)

    status = module.start_rollout()

    assert status["active"] is False
    assert status["last_error"] == "policy preflight has not passed"
    control.execute_trajectory.assert_not_called()


def test_preflight_never_sends_a_trajectory(make_runtime: RuntimeFactory) -> None:
    policy = FakePolicy(_action_chunk())
    module, control = make_runtime(policy)
    _provide_observation(module)

    status = module.preflight_rollout()

    assert status["policy_ready"] is True
    control.execute_trajectory.assert_not_called()
    control.cancel_trajectory.assert_not_called()


def test_preflight_requires_the_configured_coordinator_task(
    make_runtime: RuntimeFactory,
) -> None:
    policy = FakePolicy(_action_chunk())
    module, control = make_runtime(policy)
    _provide_observation(module)
    control.list_tasks.return_value = ["another_task"]

    status = module.preflight_rollout()

    assert status["policy_ready"] is False
    assert "missing trajectory task" in (status["last_error"] or "")
    assert policy.config_load_count == 0


@pytest.mark.parametrize(
    ("positions", "names", "message"),
    [
        ([0.0, 0.0, 0.0, float("nan")], JOINTS, "non-finite positions"),
        ([0.0, 0.0, 0.0], JOINTS[:-1], "missing configured joints"),
    ],
)
def test_preflight_rejects_invalid_live_joints(
    make_runtime: RuntimeFactory,
    positions: list[float],
    names: list[str],
    message: str,
) -> None:
    policy = FakePolicy(_action_chunk())
    module, control = make_runtime(policy)
    timestamp = time.time()
    module._on_color_image(
        Image(data=np.zeros((4, 5, 3), dtype=np.uint8), format=ImageFormat.RGB, ts=timestamp)
    )
    module._on_joint_state(JointState(ts=timestamp, name=names, position=positions))

    status = module.preflight_rollout()

    assert status["policy_ready"] is False
    assert message in (status["last_error"] or "")
    control.execute_trajectory.assert_not_called()


@pytest.mark.parametrize(
    ("image", "image_format"),
    [
        (np.zeros((8, 8, 3), dtype=np.uint8), ImageFormat.RGB),
        (np.zeros((4, 5, 3), dtype=np.uint8), ImageFormat.BGR),
    ],
)
def test_preflight_requires_exact_live_rgb_contract(
    make_runtime: RuntimeFactory,
    image: NDArray[np.uint8],
    image_format: ImageFormat,
) -> None:
    policy = FakePolicy(_action_chunk())
    module, control = make_runtime(policy)
    timestamp = time.time()
    module._on_color_image(Image(data=image, format=image_format, ts=timestamp))
    module._on_joint_state(JointState(ts=timestamp, name=JOINTS, position=[0.0] * len(JOINTS)))

    status = module.preflight_rollout()

    assert status["policy_ready"] is False
    assert "no camera image" in (status["last_error"] or "")
    control.execute_trajectory.assert_not_called()


@pytest.mark.parametrize(
    ("lower", "upper", "message"),
    [
        ([-1.0] * 3, [1.0] * 3, "range shape"),
        ([-1.0, -1.0, -1.0, float("nan")], [1.0] * 4, "non-finite"),
        ([2.0] * 4, [1.0] * 4, "min greater than max"),
    ],
)
def test_preflight_rejects_invalid_checkpoint_action_bounds(
    make_runtime: RuntimeFactory,
    lower: list[float],
    upper: list[float],
    message: str,
) -> None:
    policy = FakePolicy(_action_chunk(), action_lower=lower, action_upper=upper)
    module, control = make_runtime(policy)
    _provide_observation(module)

    status = module.preflight_rollout()

    assert status["policy_ready"] is False
    assert message in (status["last_error"] or "")
    control.execute_trajectory.assert_not_called()


def test_preflight_rejects_unavailable_cuda(
    make_runtime: RuntimeFactory,
    mocker: pytest_mock.MockerFixture,
) -> None:
    policy = FakePolicy(_action_chunk())
    module, control = make_runtime(policy, device="cuda")
    _provide_observation(module)
    mocker.patch.object(torch.cuda, "is_available", return_value=False)

    status = module.preflight_rollout()

    assert status["policy_ready"] is False
    assert "CUDA is not available" in (status["last_error"] or "")
    control.execute_trajectory.assert_not_called()


@pytest.mark.parametrize("grip", ["left_grip", "right_grip"])
def test_grip_takeover_stops_rollout_until_explicit_restart(
    make_runtime: RuntimeFactory, grip: str
) -> None:
    module, control = make_runtime(FakePolicy(_action_chunk()))
    _provide_observation(module)
    _preflight(module)
    module.start_rollout()
    wait_until(lambda: control.execute_trajectory.call_count > 0, timeout=1)
    held = Buttons()
    setattr(held, grip, True)

    module._on_teleop_buttons(held)
    wait_until(lambda: not module.rollout_status()["active"], timeout=1)
    assert module.start_rollout()["active"] is False
    assert "release" in (module.rollout_status()["last_error"] or "")
    submissions = control.execute_trajectory.call_count
    module._on_teleop_buttons(Buttons())
    assert module.rollout_status()["active"] is False
    assert control.execute_trajectory.call_count == submissions
    _provide_observation(module)
    assert module.start_rollout()["active"] is True
    module.stop_rollout()


def test_grip_during_inference_discards_result_without_blocking_input(
    make_runtime: RuntimeFactory, mocker: pytest_mock.MockerFixture
) -> None:
    module, control = make_runtime(FakePolicy(_action_chunk()))
    _provide_observation(module)
    _preflight(module)
    predicting = Event()
    release_prediction = Event()

    def predict(*args: Any, **kwargs: Any) -> NDArray[np.float32]:
        predicting.set()
        assert release_prediction.wait(timeout=2)
        return _action_chunk()[None, :]

    mocker.patch.object(module, "_predict", side_effect=predict)
    module.start_rollout()
    try:
        assert predicting.wait(timeout=1)
        held = Buttons()
        held.right_grip = True
        module._on_teleop_buttons(held)
        module._on_teleop_buttons(Buttons())
        assert module._stop_event.is_set()
        control.execute_trajectory.assert_not_called()
    finally:
        release_prediction.set()
        module.stop_rollout()
    control.execute_trajectory.assert_not_called()
    assert module.rollout_status()["active"] is False


def test_stopping_inactive_policy_leaves_planner_trajectory_alone(
    make_runtime: RuntimeFactory,
) -> None:
    module, control = make_runtime(FakePolicy(_action_chunk()))
    module.stop_rollout()
    held = Buttons()
    held.right_grip = True
    module._on_teleop_buttons(held)
    control.cancel_trajectory.assert_not_called()


def _planar_guard(**limits: Any) -> ChunkGuardConfig:
    """Three 0.1 m links turning about z by the first three joints; the last joint is free."""
    return ChunkGuardConfig(
        chain=[
            ChainLink(joint=JOINTS[0]),
            ChainLink(xyz=(0.1, 0.0, 0.0), joint=JOINTS[1]),
            ChainLink(xyz=(0.1, 0.0, 0.0), joint=JOINTS[2]),
            ChainLink(xyz=(0.1, 0.0, 0.0)),
        ],
        **{
            "max_start_jump_m": 0.04,
            "max_step_m": 0.03,
            "workspace_min": (0.0, -0.5, -0.1),
            "workspace_max": (0.5, 0.5, 0.1),
            **limits,
        },
    )


def _near(positions: list[float], steps: int = 3) -> NDArray[np.float32]:
    """A chunk that drifts the joints by 0.01 rad per step from ``positions``."""
    return np.asarray(
        [[value + 0.01 * (step + 1) for value in positions] for step in range(steps)],
        dtype=np.float32,
    )


def test_guard_passes_a_chunk_near_the_tool(make_runtime: RuntimeFactory) -> None:
    positions = [0.0, 0.1, 0.2, 0.3]
    module, control = make_runtime(
        FakePolicy(_near(positions), n_action_steps=2), guard=_planar_guard()
    )
    _provide_observation(module, positions=positions)

    _preflight(module)
    module.start_rollout()
    wait_until(lambda: control.execute_trajectory.call_count >= 1, timeout=1.0)
    module.stop_rollout()

    assert module.rollout_status()["last_error"] is None


@pytest.mark.parametrize(
    ("actions", "message"),
    [
        # joint1 swings the whole chain 1.5 rad: the first target is far away
        (np.asarray([[1.5, 0.1, 0.2, 0.3]] * 3, dtype=np.float32), "first target"),
        # the second executed action swings it 0.5 rad
        (
            np.asarray(
                [[0.01, 0.1, 0.2, 0.3], [0.51, 0.1, 0.2, 0.3], [0.52, 0.1, 0.2, 0.3]],
                dtype=np.float32,
            ),
            "step 1",
        ),
    ],
)
def test_guard_refuses_a_jumping_chunk_before_sending_it(
    make_runtime: RuntimeFactory, actions: NDArray[np.float32], message: str
) -> None:
    module, control = make_runtime(FakePolicy(actions), guard=_planar_guard())
    _provide_observation(module, positions=[0.0, 0.1, 0.2, 0.3])

    _preflight(module)
    module.start_rollout()

    wait_until(lambda: module.rollout_status()["active"] is False, timeout=1.0)
    error = module.rollout_status()["last_error"] or ""
    assert "refused an unsafe action chunk" in error
    assert message in error
    control.execute_trajectory.assert_not_called()
    control.cancel_trajectory.assert_called_with()


def test_guard_refuses_a_chunk_leaving_the_box(make_runtime: RuntimeFactory) -> None:
    positions = [0.0, 0.1, 0.2, 0.3]
    # the tool starts near y = 0.05 m; the box ends at y = 0.06 m
    guard = _planar_guard(workspace_max=(0.5, 0.06, 0.1), max_step_m=0.5, max_start_jump_m=0.5)
    actions = np.asarray([[0.0, 0.1, 0.2, 0.3], [0.2, 0.1, 0.2, 0.3]], dtype=np.float32)
    module, control = make_runtime(FakePolicy(actions, n_action_steps=2), guard=guard)
    _provide_observation(module, positions=positions)

    _preflight(module)
    module.start_rollout()

    wait_until(lambda: module.rollout_status()["active"] is False, timeout=1.0)
    assert "outside the workspace box" in (module.rollout_status()["last_error"] or "")
    control.execute_trajectory.assert_not_called()


def test_preflight_and_start_refuse_a_tool_outside_the_box(make_runtime: RuntimeFactory) -> None:
    positions = [0.0, 0.1, 0.2, 0.3]
    module, control = make_runtime(
        FakePolicy(_near(positions)), guard=_planar_guard(workspace_min=(0.35, -0.5, -0.1))
    )
    _provide_observation(module, positions=positions)

    status = module.preflight_rollout()

    assert status["policy_ready"] is False
    assert "outside the guard's workspace box" in (status["last_error"] or "")
    assert module.start_rollout()["active"] is False
    control.execute_trajectory.assert_not_called()


def test_preview_predicts_clips_and_guards_without_sending(make_runtime: RuntimeFactory) -> None:
    actions = np.asarray([[1.5, 0.1, 0.2, 2.0]] * 3, dtype=np.float32)
    policy = FakePolicy(actions, action_lower=[-10.0] * 4, action_upper=[10.0, 10.0, 10.0, 1.0])
    module, control = make_runtime(policy, guard=_planar_guard())
    _provide_observation(module, positions=[0.0, 0.1, 0.2, 0.3])
    _preflight(module)

    preview = module.preview_rollout()

    np.testing.assert_allclose(preview["state"], [0.0, 0.1, 0.2, 0.3], atol=1e-6)
    np.testing.assert_allclose(preview["actions"], [[1.5, 0.1, 0.2, 1.0]] * 2, atol=1e-6)
    assert preview["clipped_joints"] == [JOINTS[3]]
    assert "first target" in (preview["guard_problem"] or "")
    assert preview["inference_s"] >= 0.0
    control.execute_trajectory.assert_not_called()
    control.cancel_trajectory.assert_not_called()
    assert module.rollout_status()["active"] is False


def test_preview_requires_a_passed_preflight(make_runtime: RuntimeFactory) -> None:
    module, control = make_runtime(FakePolicy(_action_chunk()))
    _provide_observation(module)

    with pytest.raises(RuntimeError, match="preflight"):
        module.preview_rollout()
    control.execute_trajectory.assert_not_called()


def test_max_chunks_runs_that_many_full_chunks_then_stops(make_runtime: RuntimeFactory) -> None:
    policy = FakePolicy(_action_chunk(), n_action_steps=2)
    module, control = make_runtime(policy)
    _provide_observation(module)
    _preflight(module)

    started = time.monotonic()
    assert module.start_rollout(max_chunks=2)["active"] is True
    wait_until(lambda: not module.rollout_status()["active"], timeout=2.0)

    # two chunks of 2 steps at 50 Hz, each executed for its full 0.04 s
    assert time.monotonic() - started >= 0.08
    status = module.rollout_status()
    assert control.execute_trajectory.call_count == 2
    assert status["chunks_accepted"] == 2
    assert status["last_error"] is None
    control.cancel_trajectory.assert_called_once()


@pytest.mark.parametrize("max_chunks", [0, -1, True, 1.5])
def test_start_refuses_a_bad_max_chunks(make_runtime: RuntimeFactory, max_chunks: Any) -> None:
    module, control = make_runtime(FakePolicy(_action_chunk(), n_action_steps=2))
    _provide_observation(module)
    _preflight(module)

    status = module.start_rollout(max_chunks=max_chunks)

    assert status["active"] is False
    assert "max_chunks must be a positive integer" in (status["last_error"] or "")
    control.execute_trajectory.assert_not_called()


_START = [0.0, 0.1, 0.2, 0.3]


def _sweep(steps: int) -> NDArray[np.float32]:
    """A chunk that turns joint1 by 0.02 rad per step: about 6 mm of tool per step."""
    return np.asarray([[0.02 * (step + 1), *_START[1:]] for step in range(steps)], dtype=np.float32)


class _Arm:
    """Publishes joint states from a thread: still at the start, or following the chunk."""

    def __init__(self, module: LeRobotPolicyRuntime, chunk: NDArray[np.float32] | None) -> None:
        self.module = module
        self.chunk = chunk
        self.started: float | None = None
        self.done = Event()
        self.thread = Thread(target=self._run, daemon=True)

    def accept(self, *_args: object) -> TrajectoryExecutionResult:
        self.started = time.monotonic()
        return TrajectoryExecutionResult(TrajectoryExecutionStatus.ACCEPTED)

    def _run(self) -> None:
        while not self.done.wait(0.005):
            position = list(_START)
            if self.chunk is not None and self.started is not None:
                knots = np.vstack([_START, self.chunk])
                step = (time.monotonic() - self.started) * 50.0  # the runtime's fps
                position = [float(np.interp(step, np.arange(len(knots)), c)) for c in knots.T]
            self.module._on_joint_state(JointState(ts=time.time(), name=JOINTS, position=position))

    def __enter__(self) -> "_Arm":
        self.thread.start()
        return self

    def __exit__(self, *_exc: object) -> None:
        self.done.set()
        self.thread.join(timeout=1.0)


def _tracking_guard() -> ChunkGuardConfig:
    return _planar_guard(max_tracking_error_m=0.01, tracking_lag_s=0.02)


def test_tracking_stops_an_arm_that_stays_behind(make_runtime: RuntimeFactory) -> None:
    chunk = _sweep(20)  # 0.4 s, 12 cm of tool travel
    module, control = make_runtime(FakePolicy(chunk, n_action_steps=20), guard=_tracking_guard())
    _provide_observation(module, positions=_START)
    with _Arm(module, chunk=None) as arm:  # blocked: never leaves the start
        control.execute_trajectory.side_effect = arm.accept
        _preflight(module)
        module.start_rollout()
        wait_until(lambda: module.rollout_status()["active"] is False, timeout=2.0)

    status = module.rollout_status()
    assert "off the chunk's path" in (status["last_error"] or "")
    assert control.execute_trajectory.call_count == 1
    control.cancel_trajectory.assert_called_with()


def test_tracking_lets_an_arm_that_follows_finish(make_runtime: RuntimeFactory) -> None:
    chunk = _sweep(20)
    module, control = make_runtime(FakePolicy(chunk, n_action_steps=20), guard=_tracking_guard())
    _provide_observation(module, positions=_START)
    with _Arm(module, chunk=chunk) as arm:
        control.execute_trajectory.side_effect = arm.accept
        _preflight(module)
        module.start_rollout(max_chunks=1)
        wait_until(lambda: module.rollout_status()["active"] is False, timeout=2.0)

    status = module.rollout_status()
    assert status["last_error"] is None
    assert status["chunks_accepted"] == 1


def test_tracking_stops_when_joint_states_go_stale(make_runtime: RuntimeFactory) -> None:
    still = np.asarray([_START] * 40, dtype=np.float32)  # 0.8 s, longer than the 0.5 s age limit
    module, control = make_runtime(FakePolicy(still, n_action_steps=40), guard=_tracking_guard())
    _provide_observation(module, positions=_START)  # and then no more joint states

    _preflight(module)
    module.start_rollout()
    wait_until(lambda: module.rollout_status()["active"] is False, timeout=2.0)

    assert "went stale" in (module.rollout_status()["last_error"] or "")
    control.cancel_trajectory.assert_called_with()
