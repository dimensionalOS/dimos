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

"""HTTP client policy module driving trajectory chunks from a Pi inference server."""

from __future__ import annotations

import base64
from threading import Condition, Event, RLock, Thread, current_thread
import time
from typing import Any, Literal, TypeAlias, TypedDict

import cv2
import numpy as np
from numpy.typing import NDArray
from pydantic import Field, field_validator, model_validator
from reactivex.disposable import Disposable
import requests

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.control.tasks.trajectory_task.trajectory_task import (
    JOINT_TRAJECTORY_TASK_NAME,
    TrajectoryExecutionStatus,
)
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In
from dimos.imitation.policy.lerobot.module import PolicyControlSpec
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.msgs.trajectory_msgs.TrajectoryPoint import TrajectoryPoint
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

DEFAULT_PI_SERVER_URL = "http://127.0.0.1:8765"
DEFAULT_PI_TASK = "put the yellow cube on the blue cube"
DEFAULT_PI_FPS = 30.0
DEFAULT_PI_HORIZON = 15
DEFAULT_IMAGE_WIDTH = 640
DEFAULT_IMAGE_HEIGHT = 480
DEFAULT_JPEG_QUALITY = 95

# Gripper squeeze hysteresis tailored to passive next_state datasets (open ~0.0676 m,
# closed contact on a 40 mm cube ~0.0339 m).
GRIPPER_OPEN_CMD_M = 0.068
GRIPPER_CLOSE_CMD_M = 0.020
GRIPPER_CLOSE_THRESH_M = 0.048
GRIPPER_OPEN_THRESH_M = 0.052
GRIPPER_MAX_STROKE_M = 0.070
GRIPPER_INIT_CLOSED_THRESH_M = 0.045

GripperMode: TypeAlias = Literal["squeeze", "direct"]


class PiRolloutStatus(TypedDict):
    """Runtime status snapshot for ``PiHttpPolicyModule``."""

    active: bool
    server_url: str
    task: str
    observations_ready: bool
    chunks_accepted: int
    last_infer_ms: float | None
    last_error: str | None


def encode_rgb_to_jpeg_b64(
    rgb: NDArray[np.uint8],
    *,
    width: int = DEFAULT_IMAGE_WIDTH,
    height: int = DEFAULT_IMAGE_HEIGHT,
    quality: int = DEFAULT_JPEG_QUALITY,
) -> str:
    """Resize if needed and JPEG-encode an RGB frame identically to training data."""
    if rgb.shape[:2] != (height, width):
        rgb = np.asarray(
            cv2.resize(rgb, (width, height), interpolation=cv2.INTER_AREA),
            dtype=np.uint8,
        )
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    ok, encoded = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
        raise RuntimeError("Failed to encode wrist RGB frame to JPEG")
    return base64.b64encode(encoded.tobytes()).decode("ascii")


class PiHttpPolicyConfig(ModuleConfig):
    """Configuration for closed-loop trajectory rollout from a Pi HTTP server.

    Attributes:
        server_url: Base URL of the Pi HTTP inference service exposing
            ``/health``, ``/reset``, and ``/infer``.
        task: Natural-language instruction sent with each ``/infer`` request.
        joint_names: Ordered coordinator joint names matching the policy's state
            and action vectors, e.g. ``["arm/joint1", ..., "arm/gripper"]``.
        gripper_joint: Optional joint name in ``joint_names`` treated as the
            prismatic gripper opening in metres.
        gripper_mode: ``"squeeze"`` applies hysteresis so contact-width
            predictions command firm close/open targets; ``"direct"`` clips the
            predicted width to ``[0, 0.070]`` m.
        fps: Control frequency in Hz used to stamp trajectory points.
        horizon: Number of action steps requested per chunk from ``/infer``.
        max_step_rad: Per-step slew limit in radians applied sequentially to
            non-gripper joints across each predicted chunk.
        joint_lower: Optional lower position bounds keyed by joint name.
        joint_upper: Optional upper position bounds keyed by joint name.
        image_width: Target width in pixels for JPEG encoding.
        image_height: Target height in pixels for JPEG encoding.
        jpeg_quality: OpenCV JPEG quality in ``[1, 100]``.
        max_observation_age_s: Maximum age in seconds of image and joint feedback.
        observation_wait_timeout_s: Seconds to wait at rollout start for initial
            camera and joint-state messages.
        request_timeout_s: HTTP timeout in seconds for ``/health``, ``/reset``,
            and ``/infer``.
        auto_start: Start querying and submitting chunks automatically once the
            module starts and observations arrive.
    """

    server_url: str = Field(default=DEFAULT_PI_SERVER_URL, min_length=1)
    task: str = Field(default=DEFAULT_PI_TASK, min_length=1)
    joint_names: list[str] = Field(min_length=1)
    gripper_joint: str | None = "arm/gripper"
    gripper_mode: GripperMode = "squeeze"
    fps: float = Field(default=DEFAULT_PI_FPS, gt=0.0, allow_inf_nan=False)
    horizon: int = Field(default=DEFAULT_PI_HORIZON, ge=1)
    max_step_rad: float = Field(default=0.08, gt=0.0, allow_inf_nan=False)
    joint_lower: dict[str, float] = Field(default_factory=dict)
    joint_upper: dict[str, float] = Field(default_factory=dict)
    image_width: int = Field(default=DEFAULT_IMAGE_WIDTH, gt=0)
    image_height: int = Field(default=DEFAULT_IMAGE_HEIGHT, gt=0)
    jpeg_quality: int = Field(default=DEFAULT_JPEG_QUALITY, ge=1, le=100)
    max_observation_age_s: float = Field(default=0.5, gt=0.0, allow_inf_nan=False)
    observation_wait_timeout_s: float = Field(default=30.0, gt=0.0, allow_inf_nan=False)
    request_timeout_s: float = Field(default=15.0, gt=0.0, allow_inf_nan=False)
    auto_start: bool = True

    @field_validator("server_url")
    @classmethod
    def _strip_server_url(cls, value: str) -> str:
        stripped = value.strip().rstrip("/")
        if not stripped:
            raise ValueError("server_url must not be blank")
        return stripped

    @field_validator("joint_names")
    @classmethod
    def _unique_joint_names(cls, names: list[str]) -> list[str]:
        if any(not name for name in names) or len(set(names)) != len(names):
            raise ValueError("joint_names must be non-empty and unique")
        return names

    @model_validator(mode="after")
    def _validate_bounds(self) -> PiHttpPolicyConfig:
        known = set(self.joint_names)
        unknown_bounds = (set(self.joint_lower) | set(self.joint_upper)) - known
        if unknown_bounds:
            raise ValueError(f"joint bounds name unknown joints: {sorted(unknown_bounds)}")
        for name in set(self.joint_lower) & set(self.joint_upper):
            if self.joint_lower[name] > self.joint_upper[name]:
                raise ValueError(f"joint_lower[{name!r}] exceeds joint_upper[{name!r}]")
        return self


class PiHttpPolicyModule(Module):
    """Query a Pi HTTP policy server and submit ``JointTrajectory`` chunks.

    Works directly with ``ControlCoordinator``'s ``JointTrajectoryTask`` and
    ``PolicyTeleopTask`` through ``PolicyControlSpec``.
    """

    config: PiHttpPolicyConfig

    color_image: In[Image]
    coordinator_joint_state: In[JointState]

    _control: PolicyControlSpec

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._lock = RLock()
        self._observation_changed = Condition(self._lock)
        self._latest_image: tuple[NDArray[np.uint8], float] | None = None
        self._latest_joint_state: JointState | None = None
        self._stop_event = Event()
        self._rollout_stop = Event()
        self._thread: Thread | None = None
        self._session: requests.Session | None = None
        self._chunks_accepted = 0
        self._last_infer_ms: float | None = None
        self._last_error: str | None = None
        self._active = False
        self._grip_closed = False

    @rpc
    def start(self) -> None:
        super().start()
        self._stop_event.clear()
        self._session = requests.Session()
        self.register_disposable(Disposable(self.color_image.subscribe(self._on_color_image)))
        self.register_disposable(
            Disposable(self.coordinator_joint_state.subscribe(self._on_joint_state))
        )
        if self.config.auto_start:
            self.start_rollout()

    @rpc
    def stop(self) -> None:
        self._stop_event.set()
        self._stop_rollout_thread()
        with self._lock:
            session = self._session
            self._session = None
        if session is not None:
            session.close()
        self._cancel_trajectory()
        super().stop()

    @rpc
    def start_rollout(self) -> PiRolloutStatus:
        """Start closed-loop chunk inference and trajectory submission."""
        with self._lock:
            if self._stop_event.is_set():
                self._last_error = "module is stopping"
                return self._status_locked()
            if self._thread is not None and self._thread.is_alive():
                return self._status_locked()
            if self._session is None:
                self._session = requests.Session()
            self._rollout_stop.clear()
            self._chunks_accepted = 0
            self._last_infer_ms = None
            self._last_error = None
            self._active = True
            self._thread = Thread(
                target=self._run_rollout,
                name="pi-http-policy-rollout",
                daemon=True,
            )
            self._thread.start()
            return self._status_locked()

    @rpc
    def stop_rollout(self) -> PiRolloutStatus:
        """Stop querying new policy chunks and cancel the active trajectory."""
        self._stop_rollout_thread()
        self._cancel_trajectory()
        with self._lock:
            return self._status_locked()

    @rpc
    def rollout_status(self) -> PiRolloutStatus:
        """Return current rollout health and observation readiness."""
        with self._lock:
            return self._status_locked()

    def _stop_rollout_thread(self) -> None:
        with self._lock:
            thread = self._thread
            self._rollout_stop.set()
            self._observation_changed.notify_all()
        if thread is not None and thread is not current_thread():
            thread.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)

    def _should_stop(self) -> bool:
        return self._stop_event.is_set() or self._rollout_stop.is_set()

    def _wait_stop(self, duration_s: float) -> bool:
        return self._rollout_stop.wait(timeout=max(0.0, duration_s)) or self._stop_event.is_set()

    def _on_color_image(self, image: Image) -> None:
        if image.data.dtype != np.uint8 or image.data.ndim != 3 or image.data.shape[2] != 3:
            logger.warning("Ignoring unsupported policy image", shape=image.data.shape)
            return
        if image.format == ImageFormat.RGB:
            rgb = np.ascontiguousarray(image.data)
        elif image.format == ImageFormat.BGR:
            rgb = np.ascontiguousarray(cv2.cvtColor(image.data, cv2.COLOR_BGR2RGB))
        else:
            logger.warning("Ignoring non-RGB/BGR policy image", format=str(image.format))
            return
        stamp = image.ts if image.ts > 0.0 else time.time()
        with self._observation_changed:
            self._latest_image = (rgb, stamp)
            self._observation_changed.notify_all()

    def _on_joint_state(self, state: JointState) -> None:
        with self._observation_changed:
            self._latest_joint_state = JointState(state)
            self._observation_changed.notify_all()

    def _snapshot_observation_locked(
        self, now: float
    ) -> tuple[NDArray[np.uint8], NDArray[np.float32], float]:
        if self._latest_image is None:
            raise RuntimeError("no camera image has been received")
        if self._latest_joint_state is None:
            raise RuntimeError("no coordinator joint state has been received")

        image, image_ts = self._latest_image
        state = self._latest_joint_state
        state_ts = state.ts if state.ts > 0.0 else now
        max_age = self.config.max_observation_age_s
        if now - image_ts > max_age:
            raise RuntimeError(f"camera image is stale by {now - image_ts:.2f}s")
        if now - state_ts > max_age:
            raise RuntimeError(f"joint state is stale by {now - state_ts:.2f}s")

        if len(state.name) != len(state.position):
            raise RuntimeError("joint state positions do not match joint names")
        positions = dict(zip(state.name, state.position, strict=True))
        missing = [name for name in self.config.joint_names if name not in positions]
        if missing:
            raise RuntimeError(f"joint state is missing configured joints: {missing}")

        vector = np.asarray(
            [positions[name] for name in self.config.joint_names],
            dtype=np.float32,
        )
        if not np.all(np.isfinite(vector)):
            raise RuntimeError("joint state contains non-finite positions")
        return image.copy(), vector, state_ts

    def _latest_state_or_fallback(self, fallback: NDArray[np.float32]) -> NDArray[np.float32]:
        with self._lock:
            try:
                _, fresh, _ = self._snapshot_observation_locked(time.time())
                return fresh
            except RuntimeError:
                return fallback

    def _wait_for_initial_observation(self) -> tuple[NDArray[np.uint8], NDArray[np.float32], float]:
        deadline = time.monotonic() + self.config.observation_wait_timeout_s
        last_reason = "observations unavailable"
        with self._observation_changed:
            while not self._should_stop():
                try:
                    return self._snapshot_observation_locked(time.time())
                except RuntimeError as exc:
                    last_reason = str(exc)
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    raise RuntimeError(f"Timed out waiting for initial observations: {last_reason}")
                self._observation_changed.wait(timeout=min(0.1, remaining))
        raise RuntimeError("Rollout stopped while waiting for observations")

    def _wait_for_newer_joint_state(self, previous_ts: float, timeout_s: float = 0.2) -> None:
        deadline = time.monotonic() + timeout_s
        with self._observation_changed:
            while not self._should_stop():
                if (
                    self._latest_joint_state is not None
                    and self._latest_joint_state.ts > previous_ts
                ):
                    return
                remaining = deadline - time.monotonic()
                if remaining <= 0.0:
                    return
                self._observation_changed.wait(timeout=min(0.05, remaining))

    def _get_json(self, path: str) -> dict[str, Any]:
        with self._lock:
            session = self._session
        if session is None:
            raise RuntimeError("HTTP session is closed")
        response = session.get(
            f"{self.config.server_url}{path}",
            timeout=self.config.request_timeout_s,
        )
        response.raise_for_status()
        payload: dict[str, Any] = response.json()
        return payload

    def _post_json(self, path: str, body: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            session = self._session
        if session is None:
            raise RuntimeError("HTTP session is closed")
        response = session.post(
            f"{self.config.server_url}{path}",
            json=body,
            timeout=self.config.request_timeout_s,
        )
        response.raise_for_status()
        payload: dict[str, Any] = response.json()
        return payload

    def _map_gripper_target(self, target_width_m: float) -> float:
        if self.config.gripper_mode == "direct":
            return float(np.clip(target_width_m, 0.0, GRIPPER_MAX_STROKE_M))
        if target_width_m <= GRIPPER_CLOSE_THRESH_M:
            self._grip_closed = True
        elif target_width_m >= GRIPPER_OPEN_THRESH_M:
            self._grip_closed = False
        return GRIPPER_CLOSE_CMD_M if self._grip_closed else GRIPPER_OPEN_CMD_M

    def _shape_actions(
        self,
        anchor: NDArray[np.float32],
        raw_actions: NDArray[np.float32],
    ) -> NDArray[np.float32]:
        width = len(self.config.joint_names)
        if raw_actions.ndim != 2 or raw_actions.shape[1] != width or len(raw_actions) == 0:
            raise RuntimeError(
                f"Pi server returned invalid actions shape {raw_actions.shape}; "
                f"expected (H, {width})"
            )
        if not np.all(np.isfinite(raw_actions)):
            raise RuntimeError("Pi server returned non-finite action targets")

        gripper_idx = (
            self.config.joint_names.index(self.config.gripper_joint)
            if self.config.gripper_joint in self.config.joint_names
            else None
        )
        arm_indices = [idx for idx in range(width) if idx != gripper_idx]
        lower = np.asarray(
            [self.config.joint_lower.get(name, -np.inf) for name in self.config.joint_names],
            dtype=np.float32,
        )
        upper = np.asarray(
            [self.config.joint_upper.get(name, np.inf) for name in self.config.joint_names],
            dtype=np.float32,
        )

        shaped = np.empty_like(raw_actions, dtype=np.float32)
        prev = anchor.astype(np.float32, copy=True)
        max_step = np.float32(self.config.max_step_rad)
        for step_idx in range(len(raw_actions)):
            step = raw_actions[step_idx].astype(np.float32, copy=True)
            if arm_indices:
                step[arm_indices] = np.clip(
                    step[arm_indices],
                    prev[arm_indices] - max_step,
                    prev[arm_indices] + max_step,
                )
            if gripper_idx is not None:
                step[gripper_idx] = np.float32(self._map_gripper_target(float(step[gripper_idx])))
            step = np.clip(step, lower, upper)
            shaped[step_idx] = step
            prev = step
        return shaped

    def _build_trajectory(
        self,
        anchor: NDArray[np.float32],
        actions: NDArray[np.float32],
    ) -> JointTrajectory:
        zeros = [0.0] * len(self.config.joint_names)
        points = [
            TrajectoryPoint(
                positions=[float(value) for value in anchor],
                velocities=zeros,
                time_from_start=0.0,
            ),
            *(
                TrajectoryPoint(
                    positions=[float(value) for value in action],
                    velocities=zeros,
                    time_from_start=(index + 1) / self.config.fps,
                )
                for index, action in enumerate(actions)
            ),
        ]
        return JointTrajectory(joint_names=list(self.config.joint_names), points=points)

    def _wait_for_trajectory_task(self) -> None:
        """Wait for ``ControlCoordinator`` to finish registering ``joint_trajectory``."""
        deadline = time.monotonic() + self.config.observation_wait_timeout_s
        while not self._should_stop():
            try:
                tasks = set(self._control.list_tasks())
            except Exception:
                tasks = set()
            if JOINT_TRAJECTORY_TASK_NAME in tasks:
                return
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                raise RuntimeError(
                    f"ControlCoordinator is missing trajectory task {JOINT_TRAJECTORY_TASK_NAME!r}"
                )
            if self._wait_stop(min(0.1, remaining)):
                break
        raise RuntimeError("Rollout stopped while waiting for ControlCoordinator tasks")

    def _run_rollout(self) -> None:
        try:
            self._wait_for_trajectory_task()

            health = self._get_json("/health")
            logger.info(
                "Connected to Pi policy server",
                server_url=self.config.server_url,
                health=health,
            )

            _, initial_state, _ = self._wait_for_initial_observation()
            if self.config.gripper_joint in self.config.joint_names:
                grip_idx = self.config.joint_names.index(self.config.gripper_joint)
                self._grip_closed = bool(initial_state[grip_idx] < GRIPPER_INIT_CLOSED_THRESH_M)

            self._post_json("/reset", {})

            while not self._should_stop():
                with self._lock:
                    try:
                        image, state, state_ts = self._snapshot_observation_locked(time.time())
                    except RuntimeError as exc:
                        logger.warning("Waiting for fresh policy observation", reason=str(exc))
                        image = None
                        state = None
                        state_ts = 0.0
                if image is None or state is None:
                    if self._wait_stop(0.05):
                        break
                    continue

                image_b64 = encode_rgb_to_jpeg_b64(
                    image,
                    width=self.config.image_width,
                    height=self.config.image_height,
                    quality=self.config.jpeg_quality,
                )
                t_req = time.monotonic()
                response = self._post_json(
                    "/infer",
                    {
                        "state": [float(x) for x in state],
                        "image_jpeg_b64": image_b64,
                        "task": self.config.task,
                        "horizon": self.config.horizon,
                    },
                )
                rtt_ms = (time.monotonic() - t_req) * 1000.0
                infer_ms = float(response.get("infer_ms", rtt_ms))
                raw_actions = np.asarray(response["actions"], dtype=np.float32)

                if self._should_stop():
                    break

                anchor = self._latest_state_or_fallback(state)
                shaped = self._shape_actions(anchor, raw_actions)
                trajectory = self._build_trajectory(anchor, shaped)
                result = self._control.execute_trajectory(trajectory)

                if result.status in (
                    TrajectoryExecutionStatus.START_STATE_MISMATCH,
                    TrajectoryExecutionStatus.START_STATE_UNAVAILABLE,
                ):
                    self._wait_for_newer_joint_state(state_ts)
                    continue
                if result.status is not TrajectoryExecutionStatus.ACCEPTED:
                    raise RuntimeError(
                        result.message or f"trajectory rejected: {result.status.name}"
                    )

                with self._lock:
                    self._chunks_accepted += 1
                    self._last_infer_ms = infer_ms

                if self._wait_stop(len(shaped) / self.config.fps):
                    break
        except Exception as exc:
            with self._lock:
                self._last_error = str(exc)
            logger.exception("Pi HTTP policy rollout stopped", error=str(exc))
        finally:
            with self._lock:
                self._active = False

    def _cancel_trajectory(self) -> None:
        try:
            self._control.cancel_trajectory()
        except Exception:
            logger.warning("Cancelling policy trajectory during shutdown failed", exc_info=True)

    def _status_locked(self) -> PiRolloutStatus:
        try:
            self._snapshot_observation_locked(time.time())
            observations_ready = True
        except RuntimeError:
            observations_ready = False
        return {
            "active": self._active,
            "server_url": self.config.server_url,
            "task": self.config.task,
            "observations_ready": observations_ready,
            "chunks_accepted": self._chunks_accepted,
            "last_infer_ms": self._last_infer_ms,
            "last_error": self._last_error,
        }
