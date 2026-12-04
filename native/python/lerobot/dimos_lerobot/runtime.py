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
from dataclasses import dataclass, replace
from functools import partial
import math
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
from dimos.imitation.policy.lerobot.module import (
    LeRobotPolicyModule,
    RolloutStatus,
)
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.msgs.trajectory_msgs.TrajectoryPoint import TrajectoryPoint
from dimos.teleop.webxr.controller_types import BUTTON_ALIASES, Buttons
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

_STATE_FEATURE = "observation.state"
_ACTION_FEATURE = "action"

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
    temporal_ensemble_coeff: float | None = None


class LeRobotPolicyRuntime(LeRobotPolicyModule):
    """Concrete LeRobot implementation loaded by ``LeRobotPolicyModule``."""

    _lock: RLock
    _observation_changed: Condition
    _loaded_policy: _LoadedPolicy | None
    _latest_images: dict[str, tuple[NDArray[np.uint8], float]]
    _latest_joint_state: JointState | None
    _stop_event: Event
    _thread: Thread | None
    _chunks_accepted: int
    _last_error: str | None
    _active: bool

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._lock = RLock()
        self._observation_changed = Condition(self._lock)
        self._loaded_policy = None
        self._latest_images = {}
        self._latest_joint_state = None
        self._stop_event = Event()
        self._thread = None
        self._chunks_accepted = 0
        self._last_error = None
        self._active = False
        self._manual_control = False
        self._button_start_pending = False
        self._button_start_cancelled = False

    @rpc
    def start(self) -> None:
        super().start()
        ports = {
            "color_image": self.color_image,
            "left_wrist_image": self.left_wrist_image,
            "right_wrist_image": self.right_wrist_image,
            "overhead_image": self.overhead_image,
        }
        for port, feature in self.config.image_features.items():
            self.register_disposable(
                Disposable(ports[port].subscribe(partial(self._on_image, feature)))
            )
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
                    temporal_ensemble_coeff=loaded_policy.temporal_ensemble_coeff,
                )
            with self._lock:
                self._loaded_policy = loaded_policy
                self._snapshot_observation(time.time())
                self._last_error = None
                return self._status_locked()
        except Exception as exc:
            with self._lock:
                self._loaded_policy = None
                self._last_error = str(exc)
                return self._status_locked()

    @rpc
    def start_rollout(self) -> RolloutStatus:
        with self._lock:
            if self._button_start_pending:
                self._last_error = "Quest rollout preflight is in progress"
                return self._status_locked()
            if self._manual_control:
                self._last_error = "release the controller grips before starting rollout"
                return self._status_locked()
            if self._thread is not None and self._thread.is_alive():
                self._last_error = "a policy rollout is already active"
                return self._status_locked()
            if self._loaded_policy is None:
                self._last_error = "policy preflight has not passed"
                return self._status_locked()
            try:
                self._snapshot_observation(time.time())
            except Exception as exc:
                self._last_error = str(exc)
                return self._status_locked()

            self._stop_event.clear()
            self._chunks_accepted = 0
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

    def _on_image(self, feature: str, image: Image) -> None:
        if image.format != ImageFormat.RGB or image.data.dtype != np.uint8:
            logger.warning("Ignoring non-uint8 RGB policy image", feature=feature)
            return
        expected_shape = (self.config.image_height, self.config.image_width, 3)
        if image.data.shape != expected_shape:
            logger.warning(
                "Ignoring policy image with unexpected shape",
                feature=feature,
                shape=image.data.shape,
                expected=expected_shape,
            )
            return
        with self._lock:
            self._latest_images[feature] = (image.data.copy(order="C"), image.ts)

    def _on_joint_state(self, state: JointState) -> None:
        with self._observation_changed:
            self._latest_joint_state = JointState(state)
            self._observation_changed.notify_all()

    def _on_teleop_buttons(self, buttons: Buttons) -> None:
        with self._observation_changed:
            self._manual_control = buttons.left_grip or buttons.right_grip
            if self._manual_control:
                self._button_start_cancelled = True
                if self._active:
                    self._stop_event.set()
                    self._observation_changed.notify_all()

    def _on_button_pressed(self, buttons: Buttons) -> None:
        # Stop takes precedence even when the toggle is pressed in the same event.
        if any(
            bool(getattr(buttons, BUTTON_ALIASES.get(name, name)))
            for name in self.config.stop_buttons
        ):
            self.stop_rollout()
            return
        button = BUTTON_ALIASES.get(self.config.rollout_button, self.config.rollout_button)
        if not bool(getattr(buttons, button)):
            return
        with self._lock:
            if self._button_start_pending:
                # A second press cancels the pending start, not the checkpoint load.
                self._button_start_cancelled = True
                return
            if not self._active:
                if (
                    self.config.auto_preflight_on_button
                    and not self._manual_control
                    and self._loaded_policy is None
                ):
                    self._button_start_pending = True
                    self._button_start_cancelled = False
                    # Keep the subscriber free to receive stop and grip events during load.
                    Thread(
                        target=self._preflight_and_start_from_button,
                        name="lerobot-button-preflight",
                        daemon=True,
                    ).start()
                else:
                    self.start_rollout()
                return
        self.stop_rollout()

    def _preflight_and_start_from_button(self) -> None:
        status = self.preflight_rollout()
        with self._lock:
            self._button_start_pending = False
            if self._button_start_cancelled:
                return
            if status["policy_ready"] and status["observations_ready"] and not status["last_error"]:
                status = self.start_rollout()
            if status["last_error"]:
                logger.warning("Quest policy start refused", error=status["last_error"])

    def _snapshot_observation(
        self, now: float
    ) -> tuple[dict[str, NDArray[np.uint8]], NDArray[np.float32], float]:
        max_age = self.config.max_observation_age_s
        images: dict[str, NDArray[np.uint8]] = {}
        for feature in self.config.image_features.values():
            sample = self._latest_images.get(feature)
            if sample is None:
                raise RuntimeError(f"no camera image has been received for {feature}")
            image, image_ts = sample
            if not math.isfinite(image_ts) or now - image_ts > max_age or image_ts - now > max_age:
                raise RuntimeError(f"camera image is stale or has an invalid timestamp: {feature}")
            # Owned arrays are replaced, never mutated, by the callback. Inference
            # copies before handing them to LeRobot, which may modify its inputs.
            images[feature] = image
        state = self._latest_joint_state
        if state is None:
            raise RuntimeError("no coordinator joint state has been received")
        if not math.isfinite(state.ts) or now - state.ts > max_age or state.ts - now > max_age:
            raise RuntimeError("joint state is stale or has an invalid timestamp")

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
        return images, vector, state.ts

    def _load_policy(self) -> _LoadedPolicy:
        register_third_party_plugins()
        policy_config = PreTrainedConfig.from_pretrained(self.config.policy_path)
        coeff = self.config.temporal_ensemble_coeff
        if coeff is None:
            coeff = getattr(policy_config, "temporal_ensemble_coeff", None)
        if coeff is not None:
            from lerobot.policies.act.configuration_act import ACTConfig

            if not isinstance(policy_config, ACTConfig):
                raise ValueError("LeRobot temporal ensembling is only supported for ACT policies")
            if not math.isfinite(coeff) or coeff < 0:
                raise ValueError("temporal_ensemble_coeff must be finite and nonnegative")
            # Apply before construction: ACT creates the native ensembler in __init__.
            policy_config = replace(policy_config, temporal_ensemble_coeff=coeff, n_action_steps=1)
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
            temporal_ensemble_coeff=coeff,
        )

    def _validate_features(self, policy_config: PreTrainedConfig) -> None:
        inputs = policy_config.input_features or {}
        outputs = policy_config.output_features or {}
        configured_images = set(self.config.image_features.values())
        required_images = {name for name in inputs if name.startswith("observation.images.")}
        if required_images != configured_images:
            raise ValueError(
                "Policy camera features do not match the configured camera inputs: "
                f"missing camera inputs={sorted(required_images - configured_images)}, "
                f"unexpected camera inputs={sorted(configured_images - required_images)}"
            )
        if set(inputs) != configured_images | {_STATE_FEATURE}:
            raise ValueError(f"Policy has unsupported or missing inputs: {sorted(inputs)}")
        if _ACTION_FEATURE not in outputs:
            raise ValueError(f"Policy has no {_ACTION_FEATURE!r} output feature")

        state_shape = tuple(inputs[_STATE_FEATURE].shape)
        action_shape = tuple(outputs[_ACTION_FEATURE].shape)
        joint_count = len(self.config.joint_names)
        expected_image_shape = (3, self.config.image_height, self.config.image_width)
        for name in sorted(configured_images):
            image_shape = tuple(inputs[name].shape)
            if image_shape != expected_image_shape:
                raise ValueError(
                    f"Policy image shape {image_shape} for {name} does not match {expected_image_shape}"
                )
        if state_shape != (joint_count,):
            raise ValueError(
                f"Policy state dimension {state_shape} does not match {joint_count} configured joints"
            )
        if action_shape != (joint_count,):
            raise ValueError(
                f"Policy action dimension {action_shape} does not match {joint_count} configured joints"
            )

    def _predict(
        self,
        loaded_policy: _LoadedPolicy,
        images: dict[str, NDArray[np.uint8]],
        state: NDArray[np.float32],
        *,
        task: str,
    ) -> NDArray[np.float32]:
        observation: RawObservation = {
            **{feature: image.copy() for feature, image in images.items()},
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
            if loaded_policy.temporal_ensemble_coeff is not None:
                action = loaded_policy.postprocessor(loaded_policy.policy.select_action(prepared))
                # Normalize (batch, joints) to the common trajectory input shape.
                action_chunk = action.unsqueeze(1)
            else:
                predict = getattr(loaded_policy.policy, "predict_action_chunk", None)
                if not callable(predict):
                    raise TypeError("Policy does not provide predict_action_chunk()")
                action_chunk = loaded_policy.postprocessor(predict(prepared))
        return np.asarray(action_chunk.to("cpu").numpy(), dtype=np.float32)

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

            ensembled = loaded_policy.temporal_ensemble_coeff is not None
            period = loaded_policy.n_action_steps / self.config.fps
            while not self._stop_event.is_set():
                step_started = time.monotonic()
                with self._lock:
                    images, state, state_ts = self._snapshot_observation(time.time())
                action_chunk = self._predict(loaded_policy, images, state, task=self.config.task)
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
                bounded_actions = np.clip(
                    actions,
                    loaded_policy.action_lower,
                    loaded_policy.action_upper,
                )
                clipped = np.any(actions != bounded_actions, axis=0)
                if np.any(clipped):
                    logger.warning(
                        "Clipped policy actions to checkpoint range",
                        joints=[
                            name
                            for name, was_clipped in zip(
                                self.config.joint_names, clipped, strict=True
                            )
                            if was_clipped
                        ],
                    )
                actions = bounded_actions
                if self._stop_event.is_set():
                    break
                trajectory = self._trajectory(state, actions)
                if ensembled:
                    result = self._control.execute_trajectory(trajectory, advance_first_tick=True)
                else:
                    result = self._control.execute_trajectory(trajectory)
                if result.status is TrajectoryExecutionStatus.START_STATE_MISMATCH:
                    if ensembled:
                        # select_action consumed a logical step that was never submitted.
                        self._reset_policy(loaded_policy)
                    self._wait_for_newer_joint_state(state_ts)
                    continue
                if result.status is not TrajectoryExecutionStatus.ACCEPTED:
                    raise RuntimeError(
                        result.message or f"trajectory rejected: {result.status.name}"
                    )
                with self._lock:
                    self._chunks_accepted += 1
                # Keep the legacy chunk playback wait; ACT ensembling counts inference
                # and submission against its single-step period, without catch-up bursts.
                wait_s = (
                    max(0.0, period - (time.monotonic() - step_started)) if ensembled else period
                )
                self._stop_event.wait(wait_s)
        except Exception as exc:
            with self._lock:
                self._last_error = str(exc)
            logger.exception("LeRobot policy execution stopped", error=str(exc))
        finally:
            self._stop_event.set()
            cancellation_error = self._cancel_trajectory()
            reset_error = None
            if loaded_policy is not None:
                try:
                    self._reset_policy(loaded_policy)
                except Exception as exc:
                    reset_error = f"Failed to reset LeRobot policy: {exc}"
                    logger.exception(reset_error)
            with self._lock:
                if reset_error is not None and self._loaded_policy is loaded_policy:
                    self._loaded_policy = None
                for error in (cancellation_error, reset_error):
                    if error is not None:
                        self._last_error = (
                            f"{self._last_error}; {error}"
                            if self._last_error is not None
                            else error
                        )
                self._active = False

    @staticmethod
    def _reset_policy(loaded_policy: _LoadedPolicy) -> None:
        _reset(loaded_policy.policy)
        _reset(loaded_policy.preprocessor)
        _reset(loaded_policy.postprocessor)

    def _stop_policy(self) -> bool:
        with self._lock:
            thread = self._thread
            self._button_start_cancelled = True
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
        # Even a single action is a timed segment, not an instantaneous target.
        # The coordinator re-anchors replacements at its last commanded position
        # and retains the existing per-joint velocity limits.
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
