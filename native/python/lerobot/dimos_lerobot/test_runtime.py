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
from lerobot.configs.types import FeatureType, PolicyFeature
from lerobot.policies.act.configuration_act import ACTConfig
from lerobot.policies.act.modeling_act import ACTPolicy, ACTTemporalEnsembler
import numpy as np
from numpy.typing import NDArray
import pytest
import pytest_mock
import torch
from torch import Tensor

from dimos.control.coordinator import ControlCoordinator
from dimos.control.task import CoordinatorState, JointStateSnapshot
from dimos.control.tasks.trajectory_task.trajectory_task import (
    JointTrajectoryTask,
    JointTrajectoryTaskConfig,
    TrajectoryCancellationResult,
    TrajectoryCancellationStatus,
    TrajectoryExecutionResult,
    TrajectoryExecutionStatus,
)
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.protocol.rpc.pubsubrpc import LCMRPC
from dimos.teleop.webxr.controller_types import BUTTON_ALIASES, Buttons
from dimos.utils.testing.waiting import wait_until

JOINTS = [f"test_arm/joint{i}" for i in range(1, 5)]
CAMERAS = {
    f"{role}_image": f"observation.images.{role}"
    for role in ("left_wrist", "right_wrist", "overhead")
}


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
        self.upstream_config: FakeUpstreamConfig | ACTConfig = FakeUpstreamConfig(
            len(JOINTS), n_action_steps
        )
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
        multi_camera: bool = False,
        auto_preflight_on_button: bool = False,
        rollout_button: str = "A",
        stop_buttons: list[str] | None = None,
        temporal_ensemble_coeff: float | None = None,
        fps: float = 50.0,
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
        multi_camera: bool = False,
        auto_preflight_on_button: bool = False,
        rollout_button: str = "A",
        stop_buttons: list[str] | None = None,
        temporal_ensemble_coeff: float | None = None,
        fps: float = 50.0,
    ) -> tuple[LeRobotPolicyRuntime, Any]:
        def load_config(_path: str) -> FakeUpstreamConfig | ACTConfig:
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
            fps=fps,
            robot_type="test_arm",
            image_width=5,
            image_height=4,
            auto_preflight_on_button=auto_preflight_on_button,
            rollout_button=rollout_button,
            stop_buttons=stop_buttons or [],
            temporal_ensemble_coeff=temporal_ensemble_coeff,
            **({"image_features": CAMERAS} if multi_camera else {}),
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
    module._on_image(
        "observation.images.wrist", Image(data=rgb, format=ImageFormat.RGB, ts=timestamp)
    )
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


@pytest.mark.parametrize("binding", ["A", "B"])
def test_quest_button_preflights_starts_stops_and_respects_grip(
    make_runtime: RuntimeFactory, binding: str
) -> None:
    policy = FakePolicy(_action_chunk())
    module, control = make_runtime(policy, auto_preflight_on_button=True, rollout_button=binding)
    _provide_observation(module)
    pressed = Buttons()
    unused = Buttons()
    pressed.right_primary = unused.right_secondary = binding == "A"
    pressed.right_secondary = unused.right_primary = binding == "B"
    module._on_button_pressed(unused)
    assert policy.config_load_count == 0
    module._on_button_pressed(pressed)
    wait_until(lambda: control.execute_trajectory.called, timeout=1)
    assert module.rollout_status()["policy_ready"]
    assert policy.config_load_count == 1
    module._on_button_pressed(pressed)
    assert not module.rollout_status()["active"]
    control.cancel_trajectory.assert_called()

    _provide_observation(module)
    module._on_button_pressed(pressed)
    assert module.rollout_status()["active"]
    held = Buttons()
    held.right_grip = True
    module._on_teleop_buttons(held)
    wait_until(lambda: not module.rollout_status()["active"], timeout=1)
    module._on_button_pressed(pressed)
    assert "release" in (module.rollout_status()["last_error"] or "")
    module._on_teleop_buttons(Buttons())
    assert not module.rollout_status()["active"]
    assert policy.config_load_count == 1


def test_quest_y_stops_rollout_without_blocking_x_restart(make_runtime: RuntimeFactory) -> None:
    policy = FakePolicy(_action_chunk())
    module, control = make_runtime(
        policy, auto_preflight_on_button=True, rollout_button="X", stop_buttons=["Y"]
    )
    _provide_observation(module)
    toggle, stop, collection, both = Buttons(), Buttons(), Buttons(), Buttons()
    toggle.left_primary = both.left_primary = True
    stop.left_secondary = both.left_secondary = True
    collection.right_primary = collection.right_secondary = True

    for event in (collection, stop, both):
        module._on_button_pressed(event)
    assert not module.rollout_status()["active"]
    assert not module._button_start_pending
    assert policy.config_load_count == 0
    control.execute_trajectory.assert_not_called()

    module._on_button_pressed(toggle)
    wait_until(lambda: control.execute_trajectory.called, timeout=1)
    module._on_button_pressed(collection)
    assert module.rollout_status()["active"]
    module._on_button_pressed(stop)
    assert not module.rollout_status()["active"]
    control.cancel_trajectory.assert_called_once_with()

    control.execute_trajectory.reset_mock()
    _provide_observation(module)
    module._on_button_pressed(toggle)
    wait_until(lambda: control.execute_trajectory.called, timeout=1)
    assert module.rollout_status()["active"]
    assert policy.config_load_count == 1


def test_quest_button_requires_explicit_preflight_by_default(make_runtime: RuntimeFactory) -> None:
    policy = FakePolicy(_action_chunk())
    module, control = make_runtime(policy)
    _provide_observation(module)
    pressed = Buttons()
    pressed.right_primary = True
    module._on_button_pressed(pressed)
    assert module.rollout_status()["last_error"] == "policy preflight has not passed"
    assert policy.config_load_count == 0
    control.execute_trajectory.assert_not_called()


def test_quest_failed_preflight_never_starts(make_runtime: RuntimeFactory) -> None:
    module, control = make_runtime(FakePolicy(_action_chunk()), auto_preflight_on_button=True)
    pressed = Buttons()
    pressed.right_primary = True
    module._on_button_pressed(pressed)
    wait_until(lambda: not module._button_start_pending, timeout=1)
    assert "no camera image" in (module.rollout_status()["last_error"] or "")
    control.execute_trajectory.assert_not_called()


@pytest.mark.parametrize("cancel", ["grip", "button", "stop", "Y"])
def test_pending_quest_preflight_cannot_start_after_cancel(
    make_runtime: RuntimeFactory, mocker: pytest_mock.MockerFixture, cancel: str
) -> None:
    policy = FakePolicy(_action_chunk())
    module, control = make_runtime(
        policy, auto_preflight_on_button=True, rollout_button="X", stop_buttons=["Y"]
    )
    _provide_observation(module)
    entered, release = Event(), Event()
    load_policy = module._load_policy

    def load() -> Any:
        entered.set()
        assert release.wait(timeout=2)
        return load_policy()

    mocker.patch.object(module, "_load_policy", side_effect=load)
    pressed = Buttons()
    pressed.left_primary = True
    module._on_button_pressed(pressed)
    try:
        assert entered.wait(timeout=1)
        if cancel == "grip":
            held = Buttons()
            held.left_grip = True
            module._on_teleop_buttons(held)
            module._on_teleop_buttons(Buttons())
        elif cancel == "button":
            module._on_button_pressed(pressed)
            module._on_button_pressed(pressed)
        elif cancel == "Y":
            stop = Buttons()
            stop.left_secondary = True
            module._on_button_pressed(stop)
        else:
            module.stop_rollout()
        _provide_observation(module)
    finally:
        release.set()
    wait_until(lambda: not module._button_start_pending, timeout=1)
    assert module.rollout_status()["policy_ready"]
    assert not module.rollout_status()["active"]
    assert policy.config_load_count == 1
    control.execute_trajectory.assert_not_called()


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
    module._on_image(
        "observation.images.wrist",
        Image(data=np.zeros((4, 5, 3), dtype=np.uint8), format=ImageFormat.RGB, ts=timestamp),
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
    module._on_image(
        "observation.images.wrist", Image(data=image, format=image_format, ts=timestamp)
    )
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


def test_multicamera_subscriptions_require_each_fresh_image_and_preserve_roles(
    make_runtime: RuntimeFactory, mocker: pytest_mock.MockerFixture
) -> None:
    policy = FakePolicy(_action_chunk())
    policy.upstream_config.input_features = {
        **{feature: FakeFeature((3, 4, 5)) for feature in CAMERAS.values()},
        "observation.state": FakeFeature((len(JOINTS),)),
    }
    module, control = make_runtime(policy, multi_camera=True)
    ports = {
        name: mocker.Mock()
        for name in (
            *CAMERAS,
            "color_image",
            "coordinator_joint_state",
            "button_pressed",
            "teleop_buttons",
        )
    }
    for name, mock in ports.items():
        mocker.patch.object(module, name, mock)
    module.start()
    ports["color_image"].subscribe.assert_not_called()
    callbacks = {name: ports[name].subscribe.call_args.args[0] for name in CAMERAS}

    def feed(*, stale: str = "", missing: str = "") -> None:
        now = time.time()
        ports["coordinator_joint_state"].subscribe.call_args.args[0](
            JointState(ts=now, name=JOINTS, position=[0.0] * len(JOINTS))
        )
        for value, (port, callback) in enumerate(callbacks.items(), 1):
            if port != missing:
                callback(
                    Image(
                        data=np.full((4, 5, 3), value, np.uint8),
                        format=ImageFormat.RGB,
                        ts=now - 10 if port == stale else now,
                    )
                )

    feed(missing="overhead_image")
    assert "overhead" in (module.preflight_rollout()["last_error"] or "")
    for stale in CAMERAS:
        feed(stale=stale)
        status = module.preflight_rollout()
        assert not status["observations_ready"]
        assert CAMERAS[stale] in (status["last_error"] or "")
    assert policy.config_load_count == 0
    control.execute_trajectory.assert_not_called()
    feed()
    _preflight(module)
    module.start_rollout()
    wait_until(lambda: control.execute_trajectory.call_count >= 1, timeout=1)
    module.stop_rollout()
    assert policy.batch is not None
    for value, feature in enumerate(CAMERAS.values(), 1):
        image = policy.batch[feature]
        assert isinstance(image, Tensor)
        assert torch.all(image == value)


def test_checkpoint_with_additional_visual_feature_is_rejected(
    make_runtime: RuntimeFactory,
) -> None:
    policy = FakePolicy(_action_chunk())
    policy.upstream_config.input_features["observation.images.overhead"] = FakeFeature((3, 4, 5))
    module, control = make_runtime(policy)
    _provide_observation(module)
    status = module.preflight_rollout()
    assert not status["policy_ready"]
    assert "missing camera inputs=['observation.images.overhead']" in (status["last_error"] or "")
    control.execute_trajectory.assert_not_called()


class NativeTemporalPolicy(FakePolicy):
    """Use native ACT selection/reset with deterministic synthetic model predictions."""

    select_action = ACTPolicy.select_action

    def __init__(self, saved_coeff: float | None) -> None:
        super().__init__(_action_chunk(), action_upper=[0.32] * len(JOINTS))
        self.upstream_config = ACTConfig(
            device="cpu",
            chunk_size=3,
            n_action_steps=3 if saved_coeff is None else 1,
            temporal_ensemble_coeff=saved_coeff,
            input_features={
                "observation.images.wrist": PolicyFeature(FeatureType.VISUAL, (3, 4, 5)),
                "observation.state": PolicyFeature(FeatureType.STATE, (len(JOINTS),)),
            },
            output_features={"action": PolicyFeature(FeatureType.ACTION, (len(JOINTS),))},
        )
        self.config: ACTConfig
        self.temporal_ensembler: ACTTemporalEnsembler

    def eval(self) -> None:
        pass

    def reset(self) -> None:
        super().reset()
        ACTPolicy.reset(self)


def _install_native_act_constructor(
    mocker: pytest_mock.MockerFixture, policy: NativeTemporalPolicy, expected: float
) -> None:
    def construct(_path: str, *, config: ACTConfig) -> NativeTemporalPolicy:
        assert config is not policy.upstream_config
        assert config.n_action_steps == 1
        assert config.chunk_size == 3
        assert config.temporal_ensemble_coeff == expected
        policy.config = config
        policy.temporal_ensembler = ACTTemporalEnsembler(expected, config.chunk_size)
        return policy

    mocker.patch.object(policy_runtime, "get_policy_class").return_value.from_pretrained = construct


@pytest.mark.parametrize(("override", "saved"), [(0.01, None), (None, 0.01), (0.0, 0.01)])
def test_native_temporal_rollout_and_grip_restart(
    make_runtime: RuntimeFactory,
    mocker: pytest_mock.MockerFixture,
    override: float | None,
    saved: float | None,
) -> None:
    policy = NativeTemporalPolicy(saved)
    module, control = make_runtime(
        policy, temporal_ensemble_coeff=override, rollout_button="X", fps=30.0
    )
    coeff = override if override is not None else saved
    assert coeff is not None
    _install_native_act_constructor(mocker, policy, coeff)
    _provide_observation(module, positions=[0.0] * len(JOINTS))
    _preflight(module)

    accepted: list[JointTrajectory] = []
    task = JointTrajectoryTask(
        JointTrajectoryTaskConfig(
            joint_names=tuple(JOINTS), velocity_limits=dict.fromkeys(JOINTS, 1.0)
        )
    )
    coordinator = ControlCoordinator(publish_joint_state=False)
    coordinator.add_task(task, task_type="trajectory")
    measured = dict.fromkeys(JOINTS, 0.0)
    mocker.patch.object(coordinator, "get_joint_positions", return_value=measured)
    outputs: list[float] = []

    def submit(
        trajectory: JointTrajectory, *, advance_first_tick: bool
    ) -> TrajectoryExecutionResult:
        assert advance_first_tick
        result = coordinator.execute_trajectory(trajectory, advance_first_tick=advance_first_tick)
        assert result.status is TrajectoryExecutionStatus.ACCEPTED
        # At 30 Hz, 100 Hz control produces a repeating 3/3/4 tick pattern.
        tick = len(outputs)
        for i in range(1, 5 if len(accepted) == 2 else 4):
            output = task.compute(
                CoordinatorState(
                    joints=JointStateSnapshot(joint_positions=measured),
                    t_now=(tick + i) * 0.01,
                    dt=0.01,
                )
            )
            assert output is not None and output.positions is not None
            outputs.append(output.positions[-1])
        accepted.append(trajectory)
        if len(accepted) in (3, 4):
            held = Buttons()
            held.left_grip = True
            module._on_teleop_buttons(held)
        return result

    control.execute_trajectory.side_effect = submit
    control.cancel_trajectory.side_effect = coordinator.cancel_trajectory
    try:
        module.start_rollout()
        wait_until(lambda: not module.rollout_status()["active"], timeout=2.0)
        assert module.rollout_status()["last_error"] is None
        assert len(accepted) == 3
        assert policy.reset_count == 2
        assert policy.temporal_ensembler.ensembled_actions is None
        assert not task.is_active()
        assert module.start_rollout()["active"] is False  # Grip is held.
        _provide_observation(module, positions=[0.0] * len(JOINTS))
        module._on_teleop_buttons(Buttons())
        assert len(accepted) == 3  # Release never restarts.
        pressed = Buttons()
        setattr(pressed, BUTTON_ALIASES["X"], True)
        module._on_button_pressed(pressed)
        wait_until(lambda: not module.rollout_status()["active"], timeout=2.0)
        assert module.rollout_status()["last_error"] is None
        assert len(accepted) == 4
        assert (
            policy.reset_count
            == policy.preprocessor.reset_count
            == policy.postprocessor.reset_count
            == 4
        )
        assert not task.is_active()
    finally:
        module.stop_rollout()
        coordinator.stop()

    assert [len(t.points) for t in accepted] == [2] * 4
    assert [t.duration for t in accepted] == pytest.approx([1 / module.config.fps] * 4)
    assert all(t.joint_names == JOINTS for t in accepted)
    assert all(t.points[0].positions == [0.0] * len(JOINTS) for t in accepted)
    first = accepted[0].points[1].positions
    assert first == pytest.approx(policy.action_chunk[0, 0].tolist())
    assert accepted[3].points[1].positions == first
    weight = np.exp(-coeff)
    expected_second = (policy.action_chunk[0, 1] + weight * policy.action_chunk[0, 0]) / (
        1 + weight
    )
    assert accepted[1].points[1].positions == pytest.approx(
        expected_second.clamp(max=0.32).tolist()
    )
    assert accepted[1].points[1].positions[-1] == pytest.approx(0.32)
    # Every tick, including each replacement seam, makes bounded progress.
    assert np.diff([0.0, *outputs[:10]]) == pytest.approx([0.01] * 10)


def test_rejected_temporal_step_resets_before_retry(
    make_runtime: RuntimeFactory, mocker: pytest_mock.MockerFixture
) -> None:
    policy = NativeTemporalPolicy(None)
    module, control = make_runtime(policy, temporal_ensemble_coeff=0.01)
    _install_native_act_constructor(mocker, policy, 0.01)
    _provide_observation(module)
    _preflight(module)
    rejected = Event()

    def submit(
        _trajectory: JointTrajectory, *, advance_first_tick: bool
    ) -> TrajectoryExecutionResult:
        assert advance_first_tick
        if not rejected.is_set():
            rejected.set()
            return TrajectoryExecutionResult(TrajectoryExecutionStatus.START_STATE_MISMATCH)
        module._stop_event.set()
        return TrajectoryExecutionResult(TrajectoryExecutionStatus.ACCEPTED)

    control.execute_trajectory.side_effect = submit
    module.start_rollout()
    assert rejected.wait(timeout=2.0)
    _provide_observation(module)
    wait_until(lambda: not module.rollout_status()["active"], timeout=2.0)
    assert module.rollout_status()["last_error"] is None
    assert module.rollout_status()["chunks_accepted"] == 1
    first, retry = [call.args[0] for call in control.execute_trajectory.call_args_list]
    assert first.points[1].positions == retry.points[1].positions
    assert policy.reset_count == 3


def test_temporal_cadence_accounts_for_inference_and_submission(
    make_runtime: RuntimeFactory, mocker: pytest_mock.MockerFixture
) -> None:
    policy = NativeTemporalPolicy(None)
    module, control = make_runtime(policy, temporal_ensemble_coeff=0.01)
    _install_native_act_constructor(mocker, policy, 0.01)
    _provide_observation(module)
    _preflight(module)
    clock = mocker.patch.object(policy_runtime, "time", time=time.time)
    clock.monotonic.side_effect = [0.0, 0.012, 0.02, 0.07]
    waits: list[float] = []

    def wait(seconds: float) -> bool:
        waits.append(seconds)
        if len(waits) == 2:
            module._stop_event.set()
        return module._stop_event.is_set()

    mocker.patch.object(module._stop_event, "wait", side_effect=wait)
    module._run_rollout()
    assert module.rollout_status()["last_error"] is None
    assert waits == pytest.approx([0.008, 0.0])
    assert control.execute_trajectory.call_count == 2
