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

"""Run trained LeRobot policies in an isolated Python environment."""

from __future__ import annotations

from contextlib import nullcontext
from dataclasses import dataclass
from threading import Condition, Event, RLock, Thread, current_thread
import time
from typing import Any

from lerobot.configs.policies import PreTrainedConfig
from lerobot.policies.factory import get_policy_class, make_pre_post_processors
from lerobot.policies.pretrained import PreTrainedPolicy
from lerobot.policies.utils import prepare_observation_for_inference
from lerobot.processor import PolicyProcessorPipeline
from lerobot.types import PolicyAction, RobotObservation
from lerobot.utils.import_utils import register_third_party_plugins
import numpy as np
from numpy.typing import NDArray
from reactivex.disposable import Disposable
import torch

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.control.tasks.trajectory_task.trajectory_task import (
    JOINT_TRAJECTORY_TASK_NAME,
    TrajectoryExecutionStatus,
)
from dimos.core.core import rpc
from dimos.imitation.policy.lerobot.guard import (
    chunk_problem,
    outside_workspace,
    planned_path,
    tool_positions,
    tracking_error,
)
from dimos.imitation.policy.lerobot.module import (
    LeRobotPolicyModule,
    RolloutPreview,
    RolloutStatus,
)
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.msgs.trajectory_msgs.TrajectoryPoint import TrajectoryPoint
from dimos.teleop.webxr.controller_types import BUTTON_ALIASES, Buttons
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

_IMAGE_FEATURE = "observation.images.wrist"
_STATE_FEATURE = "observation.state"
_ACTION_FEATURE = "action"
# How often a running chunk's tool is compared with its plan.
_TRACKING_PERIOD_S = 0.05

RawObservation = dict[str, NDArray[np.uint8] | NDArray[np.float32]]


@dataclass(frozen=True)
class _LoadedPolicy:
    policy: PreTrainedPolicy
    device: torch.device
    preprocessor: PolicyProcessorPipeline[RobotObservation, RobotObservation]
    postprocessor: PolicyProcessorPipeline[PolicyAction, PolicyAction]
    use_amp: bool
    chunk_size: int | None
    n_action_steps: int
    action_lower: NDArray[np.float32]
    action_upper: NDArray[np.float32]


class LeRobotPolicyRuntime(LeRobotPolicyModule):
    """Concrete LeRobot implementation loaded by ``LeRobotPolicyModule``."""

    _lock: RLock
    _observation_changed: Condition
    _loaded_policy: _LoadedPolicy | None
    _latest_image: tuple[NDArray[np.uint8], float] | None
    _latest_joint_state: JointState | None
    _stop_event: Event
    _thread: Thread | None
    _chunks_accepted: int
    _max_chunks: int | None
    _last_error: str | None
    _active: bool

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._lock = RLock()
        self._observation_changed = Condition(self._lock)
        self._loaded_policy = None
        self._latest_image = None
        self._latest_joint_state = None
        self._stop_event = Event()
        self._thread = None
        self._chunks_accepted = 0
        self._max_chunks = None
        self._last_error = None
        self._active = False
        self._manual_control = False
        self._previewing = False

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(Disposable(self.color_image.subscribe(self._on_color_image)))
        self.register_disposable(
            Disposable(self.coordinator_joint_state.subscribe(self._on_joint_state))
        )
        self.register_disposable(Disposable(self.button_pressed.subscribe(self._on_button_pressed)))
        self.register_disposable(Disposable(self.teleop_buttons.subscribe(self._on_teleop_buttons)))

    @rpc
    def stop(self) -> None:
        if not self._stop_policy():
            self._cancel_after_stop_timeout()
        super().stop()

    @rpc
    def preflight_rollout(self) -> RolloutStatus:
        """Validate the checkpoint, coordinator, and live observations without moving."""
        with self._lock:
            if self._active:
                self._last_error = "cannot preflight while a policy rollout is active"
                return self._status_locked()
            loaded_policy = self._loaded_policy
            try:
                self._snapshot_observation(time.time())
            except Exception as exc:
                self._loaded_policy = None
                self._last_error = str(exc)
                return self._status_locked()

        try:
            tasks = set(self._control.list_tasks())
            if JOINT_TRAJECTORY_TASK_NAME not in tasks:
                raise RuntimeError(
                    f"ControlCoordinator is missing trajectory task {JOINT_TRAJECTORY_TASK_NAME!r}"
                )
            if loaded_policy is None:
                loaded_policy = self._load_policy()
                logger.info(
                    "Loaded LeRobot policy during preflight",
                    path=self.config.policy_path,
                    runtime_fps=self.config.fps,
                    chunk_size=loaded_policy.chunk_size,
                    n_action_steps=loaded_policy.n_action_steps,
                )
            with self._lock:
                _, state, _ = self._snapshot_observation(time.time())
                self._check_guard_start(state)
                self._loaded_policy = loaded_policy
                self._last_error = None
                return self._status_locked()
        except Exception as exc:
            with self._lock:
                self._loaded_policy = None
                self._last_error = str(exc)
                return self._status_locked()

    @rpc
    def start_rollout(self, max_chunks: int | None = None) -> RolloutStatus:
        with self._lock:
            if max_chunks is not None and (
                isinstance(max_chunks, bool) or not isinstance(max_chunks, int) or max_chunks < 1
            ):
                self._last_error = f"max_chunks must be a positive integer, not {max_chunks!r}"
                return self._status_locked()
            if self._manual_control:
                self._last_error = "release the controller grips before starting rollout"
                return self._status_locked()
            if self._thread is not None and self._thread.is_alive():
                self._last_error = "a policy rollout is already active"
                return self._status_locked()
            if self._previewing:
                self._last_error = "a preview is running"
                return self._status_locked()
            if self._loaded_policy is None:
                self._last_error = "policy preflight has not passed"
                return self._status_locked()
            try:
                _, state, _ = self._snapshot_observation(time.time())
                self._check_guard_start(state)
            except Exception as exc:
                self._last_error = str(exc)
                return self._status_locked()

            self._stop_event.clear()
            self._chunks_accepted = 0
            self._max_chunks = max_chunks
            self._last_error = None
            self._active = True
            self._thread = Thread(
                target=self._run_rollout,
                name="lerobot-policy-rollout",
                daemon=True,
            )
            self._thread.start()
            return self._status_locked()

    @rpc
    def stop_rollout(self) -> RolloutStatus:
        if not self._stop_policy():
            self._cancel_after_stop_timeout()
        return self.rollout_status()

    @rpc
    def rollout_status(self) -> RolloutStatus:
        with self._lock:
            return self._status_locked()

    def _status_locked(self) -> RolloutStatus:
        try:
            self._snapshot_observation(time.time())
            observations_ready = True
        except RuntimeError:
            observations_ready = False
        return {
            "active": self._active,
            "policy_path": self.config.policy_path,
            "task": self.config.task,
            "device": self.config.device,
            "policy_ready": self._loaded_policy is not None,
            "observations_ready": observations_ready,
            "chunks_accepted": self._chunks_accepted,
            "last_error": self._last_error,
        }

    def _on_color_image(self, image: Image) -> None:
        if image.format != ImageFormat.RGB or image.data.dtype != np.uint8:
            logger.warning("Ignoring non-uint8 RGB policy image", image=str(image))
            return
        expected_shape = (self.config.image_height, self.config.image_width, 3)
        if image.data.shape != expected_shape:
            logger.warning(
                "Ignoring policy image with unexpected shape",
                shape=image.data.shape,
                expected=expected_shape,
            )
            return
        with self._lock:
            self._latest_image = (np.ascontiguousarray(image.data), image.ts)

    def _on_joint_state(self, state: JointState) -> None:
        with self._observation_changed:
            self._latest_joint_state = JointState(state)
            self._observation_changed.notify_all()

    def _on_teleop_buttons(self, buttons: Buttons) -> None:
        with self._observation_changed:
            self._manual_control = buttons.left_grip or buttons.right_grip
            if self._manual_control and self._active:
                self._stop_event.set()
                self._observation_changed.notify_all()

    def _on_button_pressed(self, buttons: Buttons) -> None:
        button = BUTTON_ALIASES.get(self.config.rollout_button, self.config.rollout_button)
        if not bool(getattr(buttons, button)):
            return
        with self._lock:
            active = self._active
        if active:
            self.stop_rollout()
        else:
            self.start_rollout()

    def _snapshot_observation(
        self, now: float
    ) -> tuple[NDArray[np.uint8], NDArray[np.float32], float]:
        if self._latest_image is None:
            raise RuntimeError("no camera image has been received")
        if self._latest_joint_state is None:
            raise RuntimeError("no coordinator joint state has been received")

        image, image_ts = self._latest_image
        state = self._latest_joint_state
        max_age = self.config.max_observation_age_s
        if now - image_ts > max_age:
            raise RuntimeError(f"camera image is stale by {now - image_ts:.2f}s")
        if now - state.ts > max_age:
            raise RuntimeError(f"joint state is stale by {now - state.ts:.2f}s")

        positions = dict(zip(state.name, state.position, strict=False))
        missing = [name for name in self.config.joint_names if name not in positions]
        if missing:
            raise RuntimeError(f"joint state is missing configured joints: {missing}")
        vector = np.asarray(
            [positions[name] for name in self.config.joint_names],
            dtype=np.float32,
        )
        if not np.all(np.isfinite(vector)):
            raise RuntimeError("joint state contains non-finite positions")
        return image.copy(), vector, state.ts

    def _load_policy(self) -> _LoadedPolicy:
        register_third_party_plugins()
        policy_config = PreTrainedConfig.from_pretrained(self.config.policy_path)
        if self.config.device is not None:
            policy_config.device = self.config.device
        if policy_config.device is None:
            raise RuntimeError("LeRobot did not resolve an inference device")

        self._validate_features(policy_config)
        device = torch.device(policy_config.device)
        if device.type == "cuda" and not torch.cuda.is_available():
            raise RuntimeError(
                f"Policy requested device {policy_config.device!r}, but CUDA is not available"
            )

        policy_class = get_policy_class(policy_config.type)
        loaded_policy = policy_class.from_pretrained(self.config.policy_path, config=policy_config)
        preprocessor, postprocessor = make_pre_post_processors(
            policy_cfg=policy_config,
            pretrained_path=self.config.policy_path,
            preprocessor_overrides={"device_processor": {"device": str(device)}},
        )
        action_lower, action_upper = _checkpoint_action_bounds(
            postprocessor,
            len(self.config.joint_names),
        )
        return _LoadedPolicy(
            policy=loaded_policy,
            device=device,
            preprocessor=preprocessor,
            postprocessor=postprocessor,
            use_amp=bool(policy_config.use_amp),
            chunk_size=_optional_int_attribute(policy_config, "chunk_size"),
            n_action_steps=_positive_int_attribute(policy_config, "n_action_steps"),
            action_lower=action_lower,
            action_upper=action_upper,
        )

    def _validate_features(self, policy_config: PreTrainedConfig) -> None:
        inputs = policy_config.input_features or {}
        outputs = policy_config.output_features or {}
        missing = {_IMAGE_FEATURE, _STATE_FEATURE} - set(inputs)
        if missing:
            raise ValueError(
                "Policy is incompatible with the DimOS single-camera runtime; "
                f"missing input features: {sorted(missing)}"
            )
        if _ACTION_FEATURE not in outputs:
            raise ValueError(f"Policy has no {_ACTION_FEATURE!r} output feature")
        if getattr(policy_config, "temporal_ensemble_coeff", None) is not None:
            raise ValueError("Policies using temporal ensembling are not supported")

        state_shape = tuple(inputs[_STATE_FEATURE].shape)
        image_shape = tuple(inputs[_IMAGE_FEATURE].shape)
        action_shape = tuple(outputs[_ACTION_FEATURE].shape)
        joint_count = len(self.config.joint_names)
        expected_image_shape = (3, self.config.image_height, self.config.image_width)
        if image_shape != expected_image_shape:
            raise ValueError(
                f"Policy image shape {image_shape} does not match {expected_image_shape}"
            )
        if not state_shape or state_shape[0] != joint_count:
            raise ValueError(
                f"Policy state dimension {state_shape} does not match {joint_count} configured joints"
            )
        if not action_shape or action_shape[0] != joint_count:
            raise ValueError(
                f"Policy action dimension {action_shape} does not match {joint_count} configured joints"
            )

    def _guard_columns(self) -> list[int]:
        assert self.config.guard is not None
        return [self.config.joint_names.index(name) for name in self.config.guard.joints]

    def _check_guard_start(self, state: NDArray[np.float32]) -> None:
        """Refuse to start with the tool already outside the guard's box."""
        guard = self.config.guard
        if guard is None:
            return
        tool = tool_positions(guard.chain, state[self._guard_columns()])
        if outside_workspace(guard, tool):
            where = ", ".join(f"{100 * value:.1f}" for value in tool)
            raise RuntimeError(
                f"the tool is at ({where}) cm, outside the guard's workspace box; "
                "move the arm to the policy's start pose"
            )

    def _guard_problem(
        self, state: NDArray[np.float32], actions: NDArray[np.float32]
    ) -> str | None:
        guard = self.config.guard
        if guard is None:
            return None
        columns = self._guard_columns()
        return chunk_problem(guard, state[columns], actions[:, columns])

    def _predict(
        self,
        loaded_policy: _LoadedPolicy,
        image: NDArray[np.uint8],
        state: NDArray[np.float32],
        *,
        task: str,
    ) -> NDArray[np.float32]:
        observation: RawObservation = {
            _IMAGE_FEATURE: image,
            _STATE_FEATURE: state,
        }
        with (
            torch.inference_mode(),
            torch.autocast(device_type="cuda")
            if loaded_policy.device.type == "cuda" and loaded_policy.use_amp
            else nullcontext(),
        ):
            prepared = prepare_observation_for_inference(
                observation,
                loaded_policy.device,
                task=task,
                robot_type=self.config.robot_type,
            )
            prepared = loaded_policy.preprocessor(prepared)
            predict = getattr(loaded_policy.policy, "predict_action_chunk", None)
            if not callable(predict):
                raise TypeError("Policy does not provide predict_action_chunk()")
            action_chunk = loaded_policy.postprocessor(predict(prepared))
        return np.asarray(action_chunk.to("cpu").numpy(), dtype=np.float32)

    def _executable_actions(
        self, loaded_policy: _LoadedPolicy, action_chunk: NDArray[np.float32]
    ) -> tuple[NDArray[np.float32], list[str]]:
        """The chunk's first ``n_action_steps`` actions clipped to the checkpoint's
        range, and the joints that clipping changed."""
        expected_width = len(self.config.joint_names)
        if action_chunk.ndim != 3 or action_chunk.shape[0] != 1:
            raise RuntimeError(
                f"policy returned action chunk shape {action_chunk.shape}, expected "
                f"(1, steps, {expected_width})"
            )
        if action_chunk.shape[2] != expected_width:
            raise RuntimeError(
                f"policy returned action width {action_chunk.shape[2]}, expected {expected_width}"
            )
        if action_chunk.shape[1] < loaded_policy.n_action_steps:
            raise RuntimeError(
                f"policy returned {action_chunk.shape[1]} action steps, but n_action_steps "
                f"is {loaded_policy.n_action_steps}"
            )
        actions = action_chunk[0, : loaded_policy.n_action_steps]
        if not np.all(np.isfinite(actions)):
            raise RuntimeError("policy returned non-finite joint targets")
        bounded_actions = np.clip(actions, loaded_policy.action_lower, loaded_policy.action_upper)
        clipped = np.any(actions != bounded_actions, axis=0)
        names = [
            name
            for name, was_clipped in zip(self.config.joint_names, clipped, strict=True)
            if was_clipped
        ]
        return bounded_actions, names

    @rpc
    def preview_rollout(self) -> RolloutPreview:
        """Predict one chunk from the live observations and return it, sending nothing."""
        with self._lock:
            if self._active or self._previewing:
                raise RuntimeError("cannot preview while a policy rollout or preview is running")
            loaded_policy = self._loaded_policy
            if loaded_policy is None:
                raise RuntimeError("policy preflight has not passed")
            now = time.time()
            image, state, state_ts = self._snapshot_observation(now)
            image_ts = self._latest_image[1] if self._latest_image is not None else now
            self._previewing = True
        try:
            started = time.perf_counter()
            self._reset_policy(loaded_policy)
            action_chunk = self._predict(loaded_policy, image, state, task=self.config.task)
            seconds = time.perf_counter() - started
            actions, clipped = self._executable_actions(loaded_policy, action_chunk)
            problem = self._guard_problem(state, actions)
        finally:
            self._reset_policy(loaded_policy)
            with self._lock:
                self._previewing = False
        return {
            "state": [float(value) for value in state],
            "actions": [[float(value) for value in action] for action in actions],
            "clipped_joints": clipped,
            "guard_problem": problem,
            "inference_s": seconds,
            "image_age_s": now - image_ts,
            "state_age_s": now - state_ts,
        }

    def _run_rollout(self) -> None:
        loaded_policy: _LoadedPolicy | None = None
        try:
            with self._lock:
                loaded_policy = self._loaded_policy
            if loaded_policy is None:
                raise RuntimeError("policy preflight has not passed")
            if self._stop_event.is_set():
                return
            self._reset_policy(loaded_policy)

            while not self._stop_event.is_set():
                with self._lock:
                    image, state, state_ts = self._snapshot_observation(time.time())
                action_chunk = self._predict(loaded_policy, image, state, task=self.config.task)
                actions, clipped = self._executable_actions(loaded_policy, action_chunk)
                if clipped:
                    logger.warning("Clipped policy actions to checkpoint range", joints=clipped)
                problem = self._guard_problem(state, actions)
                if problem is not None:
                    raise RuntimeError(f"refused an unsafe action chunk: {problem}")
                if self._stop_event.is_set():
                    break
                result = self._control.execute_trajectory(
                    self._trajectory(state, actions),
                )
                if result.status is TrajectoryExecutionStatus.START_STATE_MISMATCH:
                    self._wait_for_newer_joint_state(state_ts)
                    continue
                if result.status is not TrajectoryExecutionStatus.ACCEPTED:
                    raise RuntimeError(
                        result.message or f"trajectory rejected: {result.status.name}"
                    )
                started = time.monotonic()
                with self._lock:
                    self._chunks_accepted += 1
                    last_chunk = self._chunks_accepted == self._max_chunks
                self._follow_chunk(
                    state, actions, started, loaded_policy.n_action_steps / self.config.fps
                )
                if last_chunk:
                    break
        except Exception as exc:
            with self._lock:
                self._last_error = str(exc)
            logger.exception("LeRobot policy execution stopped", error=str(exc))
        finally:
            self._stop_event.set()
            cancellation_error = self._cancel_trajectory()
            if loaded_policy is not None:
                self._reset_policy(loaded_policy)
            with self._lock:
                if cancellation_error is not None:
                    self._last_error = (
                        f"{self._last_error}; {cancellation_error}"
                        if self._last_error is not None
                        else cancellation_error
                    )
                self._active = False

    def _follow_chunk(
        self,
        state: NDArray[np.float32],
        actions: NDArray[np.float32],
        started: float,
        duration: float,
    ) -> None:
        """Wait while an accepted chunk runs. With the guard's tracking limit, raise
        once the tool falls off the chunk's path or the joint state goes stale."""
        guard = self.config.guard
        limit = None if guard is None else guard.max_tracking_error_m
        if guard is None or limit is None:
            self._stop_event.wait(duration)
            return
        columns = self._guard_columns()
        times, planned = planned_path(
            guard, state[columns], actions[:, columns], 1.0 / self.config.fps
        )
        names = [self.config.joint_names[column] for column in columns]
        worst = 0.0
        while True:
            remaining = started + duration - time.monotonic()
            if self._stop_event.wait(max(0.0, min(_TRACKING_PERIOD_S, remaining))):
                return
            with self._lock:
                joint_state = self._latest_joint_state
            assert joint_state is not None
            age = time.time() - joint_state.ts
            if age > self.config.max_observation_age_s:
                raise RuntimeError(
                    f"joint state went stale by {age:.2f}s during a chunk; the arm may be faulted"
                )
            positions = dict(zip(joint_state.name, joint_state.position, strict=False))
            missing = [name for name in names if name not in positions]
            if missing:
                raise RuntimeError(f"joint state is missing guard joints: {missing}")
            error = tracking_error(
                guard,
                times,
                planned,
                time.monotonic() - started,
                [positions[name] for name in names],
            )
            worst = max(worst, error)
            if error > limit:
                elapsed = time.monotonic() - started
                q = [positions[name] for name in names]
                tool = tool_positions(guard.chain, q)
                plan = planned[int(np.abs(times - elapsed).argmin())]
                raise RuntimeError(
                    f"the tool is {100 * error:.1f} cm off the chunk's path "
                    f"(limit {100 * limit:.1f} cm) {elapsed:.1f}s into the chunk, at "
                    f"({_cm(tool)}) cm with the plan at ({_cm(plan)}) cm; "
                    "the arm may be blocked or faulted"
                )
            if remaining <= 0:
                logger.info("Chunk followed its path", max_tracking_error_cm=round(100 * worst, 2))
                return

    @staticmethod
    def _reset_policy(loaded_policy: _LoadedPolicy) -> None:
        _reset(loaded_policy.policy)
        _reset(loaded_policy.preprocessor)
        _reset(loaded_policy.postprocessor)

    def _stop_policy(self) -> bool:
        with self._lock:
            thread = self._thread
            self._stop_event.set()
            self._observation_changed.notify_all()
        if thread is not None and thread is not current_thread():
            thread.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
        return thread is None or not thread.is_alive()

    def _cancel_after_stop_timeout(self) -> None:
        timeout_error = f"policy rollout did not stop within {DEFAULT_THREAD_JOIN_TIMEOUT} seconds"
        cancellation_error = self._cancel_trajectory()
        with self._lock:
            self._last_error = (
                f"{timeout_error}; {cancellation_error}"
                if cancellation_error is not None
                else timeout_error
            )

    def _trajectory(
        self,
        state: NDArray[np.float32],
        actions: NDArray[np.float32],
    ) -> JointTrajectory:
        zeros = [0.0] * len(self.config.joint_names)
        points = [
            TrajectoryPoint(
                positions=[float(value) for value in state],
                velocities=zeros,
                time_from_start=0.0,
            )
        ]
        points.extend(
            TrajectoryPoint(
                positions=[float(value) for value in action],
                velocities=zeros,
                time_from_start=(index + 1) / self.config.fps,
            )
            for index, action in enumerate(actions)
        )
        return JointTrajectory(joint_names=list(self.config.joint_names), points=points)

    def _wait_for_newer_joint_state(self, previous_ts: float) -> None:
        with self._observation_changed:
            self._observation_changed.wait_for(
                lambda: self._stop_event.is_set()
                or (
                    self._latest_joint_state is not None
                    and self._latest_joint_state.ts > previous_ts
                )
            )

    def _cancel_trajectory(self) -> str | None:
        try:
            result = self._control.cancel_trajectory()
        except Exception as exc:
            logger.exception(
                "Failed to cancel policy trajectory",
            )
            return f"Failed to cancel policy trajectory: {exc}"
        if result.safe:
            return None
        message = result.message or "Policy trajectory cancellation was uncertain"
        logger.error(
            "Policy trajectory cancellation was uncertain",
            error=message,
        )
        return message


def _cm(position: NDArray[np.floating]) -> str:
    return ", ".join(f"{100 * float(value):.1f}" for value in position)


def _checkpoint_action_bounds(
    postprocessor: PolicyProcessorPipeline[PolicyAction, PolicyAction],
    expected_width: int,
) -> tuple[NDArray[np.float32], NDArray[np.float32]]:
    lower_tensor: torch.Tensor | None = None
    upper_tensor: torch.Tensor | None = None
    for step in postprocessor.steps:
        state = step.state_dict()
        if "action.min" in state and "action.max" in state:
            lower_tensor = state["action.min"]
            upper_tensor = state["action.max"]
            break
    if lower_tensor is None or upper_tensor is None:
        raise ValueError("Policy postprocessor has no action min/max statistics")

    lower = np.asarray(lower_tensor.detach().cpu().numpy(), dtype=np.float32)
    upper = np.asarray(upper_tensor.detach().cpu().numpy(), dtype=np.float32)
    expected_shape = (expected_width,)
    if lower.shape != expected_shape or upper.shape != expected_shape:
        raise ValueError(
            "Policy action range shape does not match configured joints: "
            f"min={lower.shape}, max={upper.shape}, expected={expected_shape}"
        )
    if not np.all(np.isfinite(lower)) or not np.all(np.isfinite(upper)):
        raise ValueError("Policy action range contains non-finite values")
    if np.any(lower > upper):
        raise ValueError("Policy action range has min greater than max")
    return lower, upper


def _reset(instance: object) -> None:
    reset = getattr(instance, "reset", None)
    if not callable(reset):
        raise TypeError(f"{type(instance).__name__} does not provide reset()")
    reset()


def _optional_int_attribute(instance: object, name: str) -> int | None:
    value = getattr(instance, name, None)
    if value is not None and not isinstance(value, int):
        raise TypeError(f"{name} must be an int, got {type(value).__name__}")
    return value


def _positive_int_attribute(instance: object, name: str) -> int:
    value = _optional_int_attribute(instance, name)
    if value is None or value <= 0:
        raise ValueError(f"{name} must be a positive int")
    return value
