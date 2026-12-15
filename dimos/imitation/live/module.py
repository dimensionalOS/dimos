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

"""DimOS Module for Stanford Live Imitation online collection, intervention, and rollout."""

from __future__ import annotations

from collections import deque
from collections.abc import Sequence
from concurrent.futures import Future, ThreadPoolExecutor
from dataclasses import dataclass
import json
import os
from pathlib import Path
import tempfile
import threading
import time
from typing import Any, Literal, Protocol, TypedDict
import uuid

import numpy as np
from numpy.typing import NDArray
from pydantic import Field, field_validator, model_validator
from reactivex.disposable import Disposable

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.control.tasks.trajectory_task.trajectory_task import TrajectoryExecutionStatus
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In
from dimos.imitation.live.client import (
    _is_loopback_host as _is_loopback_host,
    _LearnerClient as _LearnerClient,
)
from dimos.imitation.live.episode import EpisodeRecorder, save_bytes_atomic
from dimos.imitation.live.preview import (
    crop_and_resize as _crop_and_resize,
    render_preview_jpeg,
    render_setup_preview_jpeg,
)
from dimos.imitation.policy.lerobot.module import PolicyControlSpec
from dimos.inference.chunking import (
    SmoothingKind,
    acceleration_ratio,
    constrain_chunk,
    far_outside,
    select_prefetch,
)
from dimos.inference.wire import (
    DEFAULT_LEARNER_PORT,
    MAX_EPISODE_BYTES,
)
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.trajectory_msgs.JointTrajectory import JointTrajectory
from dimos.msgs.trajectory_msgs.TrajectoryPoint import TrajectoryPoint
from dimos.spec.utils import Spec
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

ActorPhase = Literal["READY", "PRIMING", "POLICY", "HUMAN", "REPLAY", "STOPPED", "MOVING"]


class LiveImitationStatus(TypedDict):
    """Operator-facing status of :class:`LiveImitationModule` and its connected learner."""

    phase: ActorPhase
    message: str
    episode_number: int
    episode_rows: int
    learner_connected: bool
    learner_ready: bool
    learner_episodes: int
    autonorm: int
    updates: int
    loss: float | None
    latency_p50_ms: float | None
    observations_ready: bool
    has_replay: bool
    has_reset_pose: bool
    has_gravity_float: bool
    floating: bool
    pending_uploads: int
    cameras: list[str]
    smoothing: SmoothingKind
    goal_time: float
    prefetch: int
    wire_rtt_ms: float | None


class GravityFloatSpec(Spec, Protocol):
    """Optional zero-gravity hand-guiding capability on an arm connection module."""

    def set_gravity_float(self, enabled: bool) -> bool: ...


class LiveImitationControlSpec(Spec, Protocol):
    """Typed RPC interface discovered by ``dimos imitation live control`` and ``dimos shell``."""

    def get_status(self) -> LiveImitationStatus: ...
    def connect_learner(self) -> LiveImitationStatus: ...
    def start_episode(self, mode: Literal["policy", "human"] = "policy") -> LiveImitationStatus: ...
    def takeover(self) -> LiveImitationStatus: ...
    def hand_back(self) -> LiveImitationStatus: ...
    def stop_episode(self) -> LiveImitationStatus: ...
    def mark_success(self) -> LiveImitationStatus: ...
    def mark_failure(self) -> LiveImitationStatus: ...
    def discard_last_saved(self) -> LiveImitationStatus: ...
    def replay_last(self) -> LiveImitationStatus: ...
    def go_reset(self) -> LiveImitationStatus: ...
    def save_reset_pose(self) -> LiveImitationStatus: ...
    def set_crop(self, camera: str, crop_x: int, crop_y: int, size: int) -> LiveImitationStatus: ...
    def adjust_crop(
        self, camera: str, dx: int = 0, dy: int = 0, dsize: int = 0
    ) -> LiveImitationStatus: ...
    def set_float_preview(self, enabled: bool) -> LiveImitationStatus: ...
    def save_task_config(self, path: str | None = None) -> str: ...
    def get_preview_jpeg(self, size: int = 384, overlay: bool = True) -> bytes: ...
    def get_setup_preview_jpeg(self, selected_camera: str = "", size: int = 384) -> bytes: ...


class LiveImitationConfig(ModuleConfig):
    """Configuration for :class:`LiveImitationModule`."""

    joint_names: list[str] = Field(min_length=1)
    learner_address: str = f"127.0.0.1:{DEFAULT_LEARNER_PORT}"
    token: str | None = None
    cameras: list[str] = Field(default_factory=lambda: ["external"])
    crops: dict[str, tuple[int, int, int]] = Field(default_factory=dict)
    reset_pose: list[float] | None = None
    bounds: list[tuple[float, float]] | None = None
    max_step: list[float] | None = None
    accel_limits: list[float] | None = None
    rate: float = Field(default=20.0, gt=0.0)
    chunk: int = Field(default=8, ge=2)
    execute: int = Field(default=4, ge=1)
    prefetch: int | None = Field(default=None, ge=0)
    smoothing: SmoothingKind = "poly2"
    goal_time: float = Field(default=2.0, ge=1.0)
    image_size: int = Field(default=128, ge=32)
    max_observation_age_s: float = Field(default=1.0, gt=0.0)
    task_config_path: str | None = None
    pending_uploads_dir: str | None = None
    reset_duration_s: float = Field(default=2.0, gt=0.0)
    tls: bool = False
    tls_ca: str | None = None
    allow_insecure_remote: bool = False

    @field_validator("joint_names")
    @classmethod
    def _unique_joint_names(cls, names: list[str]) -> list[str]:
        if len(set(names)) != len(names):
            raise ValueError("joint_names must not contain duplicates")
        return names

    @field_validator("cameras")
    @classmethod
    def _valid_cameras(cls, names: list[str]) -> list[str]:
        valid = {"external", "wrist"}
        if not names:
            raise ValueError("cameras must list at least one camera ('external' and/or 'wrist')")
        for name in names:
            if name not in valid:
                raise ValueError(f"unknown camera {name!r}; expected one of {sorted(valid)}")
        if len(set(names)) != len(names):
            raise ValueError("cameras must not contain duplicates")
        return names

    @model_validator(mode="after")
    def _validate_chunk_schedule(self) -> LiveImitationConfig:
        if self.execute > self.chunk:
            raise ValueError(f"execute ({self.execute}) must be <= chunk ({self.chunk})")
        if self.prefetch is not None and self.prefetch >= self.chunk:
            raise ValueError(f"prefetch ({self.prefetch}) must be < chunk ({self.chunk})")
        if (
            self.prefetch is not None
            and self.prefetch > 0
            and self.chunk - self.prefetch < self.execute
        ):
            raise ValueError(
                f"chunk - prefetch ({self.chunk} - {self.prefetch}) "
                f"must be >= execute ({self.execute})"
            )
        return self


@dataclass
class _PendingUpload:
    episode_number: int
    rows: int
    replay_of: int
    is_full_demo: bool
    payload: bytes
    upload_id: str
    spool_path: Path | None = None
    cancelled: bool = False
    attempted: bool = False


@dataclass
class _SavedEpisodeRecord:
    episode_number: int
    is_full_demo: bool
    remote_file: str | None = None
    pending: _PendingUpload | None = None
    local_path: Path | None = None


class LiveImitationModule(Module):
    """DimOS actor module for Live Imitation: collect, intervene, replay, and roll out."""

    config: LiveImitationConfig

    coordinator_joint_state: In[JointState]
    external_image: In[Image]
    wrist_image: In[Image]

    _control: PolicyControlSpec
    _gravity_float: GravityFloatSpec | None = None

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        dim = len(self.config.joint_names)
        self._dim = dim
        self._joint_index = {name: idx for idx, name in enumerate(self.config.joint_names)}

        self._obs_lock = threading.Lock()
        self._qpos = np.zeros(dim, dtype=np.float32)
        self._qvel = np.zeros(dim, dtype=np.float32)
        self._joint_seen = np.zeros(dim, dtype=bool)
        self._joint_ts = float("-inf")
        self._joint_rx_ts = np.full(dim, float("-inf"), dtype=np.float64)
        self._joint_msg_ts = np.full(dim, float("-inf"), dtype=np.float64)
        self._images: dict[str, tuple[float, NDArray[np.uint8]]] = {}

        self._crops: dict[str, tuple[int, int, int]] = dict(self.config.crops)
        self._reset_pose: NDArray[np.float32] | None = (
            np.asarray(self.config.reset_pose, dtype=np.float32)
            if self.config.reset_pose is not None
            else None
        )
        self._load_task_config_if_present()

        self._state_lock = threading.Lock()
        self._phase: ActorPhase = "READY"
        self._phase_after_reset: ActorPhase = "READY"
        self._reset_deadline = 0.0
        self._reset_max_deadline = 0.0
        self._reset_target: NDArray[np.float32] | None = None
        self._floating = False
        self._message = "Ready"
        self._episode: EpisodeRecorder | None = None
        self._episode_counter = 0
        self._last_demo_actions: list[NDArray[np.float32]] = []
        self._last_demo_number = -1
        self._current_first_views: dict[str, NDArray[np.uint8]] = {}
        self._last_demo_overlay: dict[str, NDArray[np.uint8]] = {}
        self._saved_history: list[_SavedEpisodeRecord] = []
        self._pending_uploads: deque[_PendingUpload] = deque()
        self._pending_dir_is_temp = False
        if self.config.pending_uploads_dir:
            self._pending_dir = Path(self.config.pending_uploads_dir).expanduser().resolve()
        elif self.config.task_config_path:
            task_path = Path(self.config.task_config_path).expanduser().resolve()
            task_stem = task_path.stem or "default"
            self._pending_dir = task_path.parent / f"pending_uploads_{task_stem}"
        else:
            self._pending_dir = Path(tempfile.mkdtemp(prefix="dimos_live_pending_"))
            self._pending_dir_is_temp = True
        if not self._pending_dir_is_temp and self._pending_dir.is_dir():
            self._reload_pending_uploads()
        self._demo_history: list[
            tuple[int, list[NDArray[np.float32]], dict[str, NDArray[np.uint8]]]
        ] = []
        self._replay_idx = 0
        self._replay_of = -1
        self._replay_aligned = self._replay_align_sent = False
        self._replay_align_deadline = 0.0

        self._committed: deque[NDArray[np.float32]] = deque()
        self._last_cmd: NDArray[np.float32] | None = None
        self._prev_cmd: NDArray[np.float32] | None = None
        self._late_ticks = 0
        self._req_id = 0
        self._inflight: Future[tuple[NDArray[np.float32], dict[str, Any]]] | None = None
        self._inflight_id = -1
        self._inflight_sent = 0.0
        self._inflight_start: NDArray[np.float64] | None = None
        self._inflight_vel: NDArray[np.float64] | None = None
        self._latencies: deque[float] = deque(maxlen=64)

        self._pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix="LiveImitation-rpc")
        self._upload_pool = ThreadPoolExecutor(
            max_workers=1, thread_name_prefix="LiveImitation-upload"
        )
        self._upload_future: Future[None] | None = None
        self._client = _LearnerClient(
            self.config.learner_address,
            self.config.token if self.config.token is not None else os.environ.get("LI_TOKEN", ""),
            self._build_hello(),
            tls=self.config.tls,
            tls_ca=self.config.tls_ca,
            allow_insecure_remote=self.config.allow_insecure_remote,
        )
        self._last_reconnect_try = 0.0
        self._prefetch = (
            int(self.config.prefetch)
            if self.config.prefetch is not None
            else select_prefetch(
                0.0, rate=self.config.rate, chunk=self.config.chunk, execute=self.config.execute
            )
        )
        self._stop_event = threading.Event()
        self._control_thread: threading.Thread | None = None

    def _reload_pending_uploads(self) -> None:
        import h5py

        candidates = [path for path in self._pending_dir.glob("ep_*.hdf5") if path.is_file()]
        candidates.sort(key=lambda path: (path.stat().st_mtime_ns, path.name))
        for spool_path in candidates:
            stem_parts = spool_path.stem.split("_")
            fallback_num = (
                int(stem_parts[1]) if len(stem_parts) >= 2 and stem_parts[1].isdigit() else 0
            )
            try:
                file_size = spool_path.stat().st_size
            except OSError as exc:
                logger.warning(
                    "skipping unreadable pending episode file",
                    path=str(spool_path),
                    error=str(exc),
                )
                continue
            if file_size > MAX_EPISODE_BYTES:
                self._episode_counter = max(self._episode_counter, fallback_num)
                logger.warning(
                    "skipping oversized local episode on reload",
                    path=str(spool_path),
                    size_bytes=file_size,
                    limit_bytes=MAX_EPISODE_BYTES,
                )
                continue
            try:
                with h5py.File(spool_path, "r") as handle:
                    rows = int(handle["rows/qpos"].shape[0])
                    source_arr = np.asarray(handle["rows/source"][:])
                    if "final/image" not in handle or "final/qpos" not in handle:
                        raise KeyError("missing final observation datasets")
                    replay_of = int(handle.attrs.get("replay_of", -1))
                    ep_num = int(handle.attrs.get("number", fallback_num))
                payload = spool_path.read_bytes()
            except Exception as exc:
                logger.warning(
                    "skipping corrupt pending episode file",
                    path=str(spool_path),
                    error=str(exc),
                )
                continue
            if ep_num <= 0:
                ep_num = fallback_num if fallback_num > 0 else self._episode_counter + 1
            self._episode_counter = max(self._episode_counter, ep_num)
            human_frac = float(np.mean(source_arr != 0)) if len(source_arr) else 0.0
            is_full_demo = replay_of < 0 and human_frac >= 0.99
            pending = _PendingUpload(
                episode_number=ep_num,
                rows=rows,
                replay_of=replay_of,
                is_full_demo=is_full_demo,
                payload=payload,
                upload_id=spool_path.stem,
                spool_path=spool_path,
            )
            self._pending_uploads.append(pending)
            self._saved_history.append(
                _SavedEpisodeRecord(
                    episode_number=ep_num,
                    is_full_demo=is_full_demo,
                    remote_file=None,
                    pending=pending,
                    local_path=spool_path,
                )
            )
        if self._pending_uploads:
            self._message = f"Ready ({len(self._pending_uploads)} pending upload(s))"

    def _build_hello(self) -> dict[str, Any]:
        dim = self._dim
        bounds = (
            [list(pair) for pair in self.config.bounds]
            if self.config.bounds is not None
            else [[-3.14, 3.14]] * dim
        )
        step = list(self.config.max_step) if self.config.max_step is not None else [0.15] * dim
        accel = (
            list(self.config.accel_limits)
            if self.config.accel_limits is not None
            else [300.0] * dim
        )
        size = self.config.image_size
        return {
            "rate": self.config.rate,
            "chunk": self.config.chunk,
            "execute": self.config.execute,
            "dim": dim,
            "image_shape": [size, size, 3 * len(self.config.cameras)],
            "bounds": bounds,
            "step": step,
            "accel_limits": accel,
            "cameras": list(self.config.cameras),
            "joint_names": list(self.config.joint_names),
        }

    def _load_task_config_if_present(self) -> None:
        if not self.config.task_config_path:
            return
        path = Path(self.config.task_config_path).expanduser()
        if not path.is_file():
            return
        data = json.loads(path.read_text(encoding="utf-8"))
        joints_match = True
        if "joint_names" in data:
            saved_joints = data["joint_names"]
            if not isinstance(saved_joints, list) or list(saved_joints) != list(
                self.config.joint_names
            ):
                logger.warning(
                    "ignoring saved reset_pose due to joint_names mismatch",
                    path=str(path),
                    saved_joint_names=saved_joints,
                    configured_joint_names=list(self.config.joint_names),
                )
                joints_match = False
        if (
            joints_match
            and "reset_pose" in data
            and data["reset_pose"] is not None
            and len(data["reset_pose"]) == self._dim
        ):
            self._reset_pose = np.asarray(data["reset_pose"], dtype=np.float32)
        if "crops" in data:
            for cam, vals in data["crops"].items():
                if len(vals) == 3:
                    self._crops[str(cam)] = (int(vals[0]), int(vals[1]), int(vals[2]))

    def _on_joint_state(self, msg: JointState) -> None:
        now = time.monotonic()
        msg_ts = float(msg.ts) if getattr(msg, "ts", None) else 0.0
        if msg_ts > 0.0 and (time.time() - msg_ts) > self.config.max_observation_age_s:
            return
        with self._obs_lock:
            updated = False
            for pos_idx, name in enumerate(msg.name):
                idx = self._joint_index.get(name)
                if idx is None or (msg_ts > 0.0 and msg_ts <= self._joint_msg_ts[idx]):
                    continue
                if pos_idx < len(msg.position):
                    self._qpos[idx] = float(msg.position[pos_idx])
                    self._joint_seen[idx] = True
                    self._joint_rx_ts[idx] = now
                    if msg_ts > 0.0:
                        self._joint_msg_ts[idx] = msg_ts
                    updated = True
                if pos_idx < len(msg.velocity):
                    self._qvel[idx] = float(msg.velocity[pos_idx])
            if updated:
                self._joint_ts = now

    def _on_image(self, camera: str, msg: Image) -> None:
        rgb = np.asarray(msg.to_rgb().data, dtype=np.uint8)
        with self._obs_lock:
            self._images[camera] = (time.monotonic(), rgb)

    def _snapshot(self) -> dict[str, Any] | None:
        now = time.monotonic()
        max_age = self.config.max_observation_age_s
        with self._obs_lock:
            if (
                not bool(self._joint_seen.all())
                or (now - self._joint_ts) > max_age
                or float(now - np.min(self._joint_rx_ts)) > max_age
            ):
                return None
            frames: list[NDArray[np.uint8]] = []
            for cam in self.config.cameras:
                entry = self._images.get(cam)
                if entry is None or (now - entry[0]) > max_age:
                    return None
                frames.append(
                    _crop_and_resize(entry[1], self._crops.get(cam), self.config.image_size)
                )
            return {
                "time": time.time(),
                "qpos": self._qpos.copy(),
                "qvel": self._qvel.copy(),
                "image": np.concatenate(frames, axis=-1),
            }

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(
            Disposable(self.coordinator_joint_state.subscribe(self._on_joint_state))
        )
        self.register_disposable(
            Disposable(self.external_image.subscribe(lambda img: self._on_image("external", img)))
        )
        self.register_disposable(
            Disposable(self.wrist_image.subscribe(lambda img: self._on_image("wrist", img)))
        )
        try:
            self._client.connect(timeout_s=1.0)
            self._update_prefetch()
        except OSError:
            logger.info("learner not reachable yet at start", address=self.config.learner_address)
        with self._state_lock:
            if self._client.connected and self._pending_uploads:
                self._schedule_pending_flush_unlocked()
        self._stop_event.clear()
        self._control_thread = threading.Thread(
            target=self._control_loop, daemon=True, name="LiveImitation-loop"
        )
        self._control_thread.start()

    @rpc
    def stop(self) -> None:
        self._stop_event.set()
        if self._control_thread is not None:
            self._control_thread.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
        try:
            self._set_float(False)
        except Exception:
            pass
        try:
            self._control.cancel_trajectory()
        except Exception:
            pass
        self._upload_pool.shutdown(wait=True)
        self._client.close()
        self._pool.shutdown(wait=False)
        if self._pending_dir_is_temp and self._pending_dir.is_dir():
            try:
                self._pending_dir.rmdir()
            except OSError:
                pass
        super().stop()

    def _sanitize_start_qpos(self, qpos: NDArray[np.float32]) -> list[float]:
        """Convert float32 measured joint state to float64 without float32 boundary overshoot."""
        out = [round(float(val), 7) for val in qpos]
        if self.config.bounds is not None and len(self.config.bounds) == self._dim:
            for joint_idx, (lo, hi) in enumerate(self.config.bounds):
                if lo - 1e-5 <= out[joint_idx] < lo:
                    out[joint_idx] = float(lo)
                elif hi < out[joint_idx] <= hi + 1e-5:
                    out[joint_idx] = float(hi)
        return out

    def _clamp_qpos(self, qpos: NDArray[np.float32]) -> list[float]:
        arr = np.asarray(self._sanitize_start_qpos(qpos), dtype=np.float64)
        if self.config.bounds is not None and len(self.config.bounds) == self._dim:
            bounds = np.asarray(self.config.bounds, dtype=np.float64)
            spans = bounds[:, 1] - bounds[:, 0]
            margin = np.minimum(0.06, 0.025 * spans)
            for idx, joint_name in enumerate(self.config.joint_names):
                if "gripper" in joint_name.lower() or float(spans[idx]) < 0.2:
                    margin[idx] = 0.0
            arr = np.clip(arr, bounds[:, 0] + margin, bounds[:, 1] - margin)
        return [float(val) for val in arr]

    def _sync_coordinator_hold(self) -> None:
        """Update ControlCoordinator's idle hold target to the arm's current measured pose.

        While an arm is in zero-gravity float mode, the operator moves it away from
        the coordinator's cached hold pose. Submitting a short zero-motion trajectory
        at the current pose before restoring arm stiffness ensures the coordinator's
        next tick holds the new pose instead of commanding the stale pre-float pose.
        """
        snap = self._snapshot()
        if snap is None:
            return
        q_now = self._sanitize_start_qpos(snap["qpos"])
        q_clamped = self._clamp_qpos(snap["qpos"])
        max_diff = max(
            (
                abs(raw_val - clamped_val)
                for raw_val, clamped_val in zip(q_now, q_clamped, strict=True)
            ),
            default=0.0,
        )
        duration = max(0.05, max_diff / 0.8)
        traj = JointTrajectory(
            joint_names=list(self.config.joint_names),
            points=[
                TrajectoryPoint(time_from_start=0.0, positions=q_now),
                TrajectoryPoint(time_from_start=duration, positions=q_clamped),
            ],
        )
        try:
            self._control.cancel_trajectory()
            result = self._control.execute_trajectory(traj)
            if result.status != TrajectoryExecutionStatus.ACCEPTED:
                logger.warning(
                    "coordinator hold sync trajectory was rejected",
                    status=result.status.name,
                    message=result.message,
                )
            time.sleep(min(0.35, duration))
        except Exception as exc:
            logger.warning("coordinator hold sync failed", error=str(exc))

    def _set_float(self, enabled: bool) -> bool:
        """Toggle zero-gravity hand-guiding if the connected arm exposes GravityFloatSpec."""
        if self._gravity_float is None:
            if enabled:
                logger.warning(
                    "gravity float requested but connected arm does not expose GravityFloatSpec"
                )
            self._floating = False
            return False
        if self._floating == enabled:
            return self._floating
        try:
            self._floating = bool(self._gravity_float.set_gravity_float(enabled))
        except Exception as exc:
            logger.warning("gravity float toggle failed", enabled=enabled, error=str(exc))
            return self._floating
        if not enabled and not self._floating:
            # Arm is now locked inside model limits; wait briefly for fresh settled
            # joint_state to reach ControlCoordinator, then sync its idle hold target.
            time.sleep(0.06)
            self._sync_coordinator_hold()
        return self._floating

    def _maybe_finish_reset_unlocked(self) -> None:
        if self._phase != "MOVING" or self._reset_deadline <= 0.0:
            return
        now = time.monotonic()
        if now < self._reset_deadline:
            return
        arrived = self._reset_target is None
        if not arrived and self._reset_target is not None:
            with self._obs_lock:
                arrived = bool(np.all(np.abs(self._qpos - self._reset_target) <= 0.05))
        if not arrived and now < self._reset_max_deadline:
            return
        if not arrived:
            self._control.cancel_trajectory()
        self._phase = self._phase_after_reset
        self._reset_deadline = self._reset_max_deadline = 0.0
        self._reset_target = None
        self._message = "Reset complete" if arrived else "Reset timed out"

    def _status_unlocked(self) -> LiveImitationStatus:
        self._maybe_finish_reset_unlocked()
        info = self._client.info
        learner_status = info.get("status", {})
        loss_val = learner_status.get("loss")
        return LiveImitationStatus(
            phase=self._phase,
            message=self._message,
            episode_number=self._episode_counter,
            episode_rows=len(self._episode.rows) if self._episode is not None else 0,
            learner_connected=self._client.connected,
            learner_ready=bool(info.get("ready", False)),
            learner_episodes=int(info.get("episodes", 0)),
            autonorm=int(info.get("autonorm", 10)),
            updates=int(learner_status.get("updates", 0)),
            loss=float(loss_val) if loss_val is not None else None,
            latency_p50_ms=float(np.median(self._latencies)) if self._latencies else None,
            observations_ready=self._snapshot() is not None,
            has_replay=len(self._last_demo_actions) > 0,
            has_reset_pose=self._reset_pose is not None,
            has_gravity_float=self._gravity_float is not None,
            floating=self._floating,
            pending_uploads=len(self._pending_uploads),
            cameras=list(self.config.cameras),
            smoothing=self.config.smoothing,
            goal_time=self.config.goal_time,
            prefetch=self._prefetch,
            wire_rtt_ms=self._client.wire_rtt_ms,
        )

    def _update_prefetch(self) -> None:
        """Auto-tune prefetch lead from measured wire RTT + learner probe latency when unpinned."""
        if self.config.prefetch is not None:
            self._prefetch = int(self.config.prefetch)
            return
        rtt_ms = self._client.wire_rtt_ms if self._client.wire_rtt_ms is not None else 0.0
        probe = self._client.info.get("probe")
        infer_ms = (
            float(probe["infer_ms"])
            if isinstance(probe, dict) and probe.get("infer_ms") is not None
            else 12.0
        )
        chosen = select_prefetch(
            rtt_ms,
            infer_ms,
            rate=self.config.rate,
            chunk=self.config.chunk,
            execute=self.config.execute,
        )
        self._prefetch = chosen
        logger.info(
            "auto-selected chunk prefetch",
            prefetch=chosen,
            budget_ms=round(1000.0 * chosen / self.config.rate, 1),
            wire_rtt_ms=round(rtt_ms, 2),
            infer_ms=round(infer_ms, 2),
            chunk=self.config.chunk,
            execute=self.config.execute,
        )

    def _maybe_reconnect_learner(self, *, force: bool = False) -> None:
        if self._client.connected:
            return
        now = time.monotonic()
        if not force and (now - self._last_reconnect_try) < 2.0:
            return
        self._last_reconnect_try = now
        try:
            self._client.connect(timeout_s=0.4)
            self._update_prefetch()
        except OSError:
            pass

    def _schedule_pending_flush_unlocked(self) -> None:
        if (
            not self._pending_uploads
            or self._phase in ("PRIMING", "POLICY", "REPLAY")
            or (self._upload_future is not None and not self._upload_future.done())
        ):
            return
        self._upload_future = self._upload_pool.submit(self._flush_pending_uploads_bg)

    @rpc
    def get_status(self) -> LiveImitationStatus:
        """Return current actor phase, observation readiness, and learner training metrics."""
        self._maybe_reconnect_learner()
        if self._client.connected:
            try:
                self._client.status(nonblocking=True)
            except (ConnectionError, OSError):
                pass
        with self._state_lock:
            if self._client.connected:
                self._schedule_pending_flush_unlocked()
            return self._status_unlocked()

    @rpc
    def connect_learner(self) -> LiveImitationStatus:
        """Connect (or reconnect) to the Live Imitation learner server."""
        self._client.connect(timeout_s=2.0)
        self._update_prefetch()
        with self._state_lock:
            self._message = f"Connected to learner {self.config.learner_address}"
            self._schedule_pending_flush_unlocked()
            return self._status_unlocked()

    @rpc
    def start_episode(self, mode: Literal["policy", "human"] = "policy") -> LiveImitationStatus:
        """Begin a new episode in ``human`` demonstration mode or ``policy`` rollout mode."""
        snap = self._snapshot()
        if snap is None:
            raise RuntimeError("observations not ready (check joint_state and camera streams)")
        with self._obs_lock:
            first_views = {
                cam: self._images[cam][1].copy()
                for cam in self.config.cameras
                if cam in self._images
            }
        with self._state_lock:
            self._maybe_finish_reset_unlocked()
            if self._phase != "READY":
                raise RuntimeError(f"cannot start episode while in phase {self._phase}")
            self._episode_counter += 1
            self._episode = EpisodeRecorder(self._episode_counter, self.config.rate)
            self._current_first_views = first_views
            self._replay_of = -1
            self._committed.clear()
            self._inflight = None
            self._last_cmd = snap["qpos"].copy()
            self._prev_cmd = snap["qpos"].copy()
            if (
                mode == "policy"
                and self._client.connected
                and self._client.info.get("ready", False)
            ):
                self._set_float(False)
                self._phase = "PRIMING"
                self._message = "Priming policy chunk..."
            else:
                floating = self._set_float(True)
                self._phase = "HUMAN"
                base_msg = (
                    "Recording human demo"
                    if mode == "human"
                    else "Learner not ready yet; recording human demo"
                )
                self._message = (
                    base_msg
                    if floating or self._gravity_float is not None
                    else f"{base_msg} (gravity float unavailable on this arm)"
                )
            return self._status_unlocked()

    @rpc
    def takeover(self) -> LiveImitationStatus:
        """Hand control from the policy to the human operator mid-episode (DAgger intervention)."""
        snap = self._snapshot()
        with self._state_lock:
            if self._phase not in ("POLICY", "PRIMING"):
                return self._status_unlocked()
            self._control.cancel_trajectory()
            if self._episode is not None and snap is not None:
                self._episode.boundary(snap, "takeover")
            self._committed.clear()
            self._inflight = None
            floating = self._set_float(True)
            self._phase = "HUMAN"
            self._message = (
                "Human takeover active"
                if floating or self._gravity_float is not None
                else "Human takeover active (gravity float unavailable on this arm)"
            )
            return self._status_unlocked()

    @rpc
    def hand_back(self) -> LiveImitationStatus:
        """Return control from the human operator back to the live policy mid-episode."""
        snap = self._snapshot()
        if snap is None:
            raise RuntimeError("observations not ready for hand_back")
        with self._state_lock:
            if self._phase != "HUMAN":
                return self._status_unlocked()
            if not (self._client.connected and self._client.info.get("ready", False)):
                self._message = "Learner not ready yet (use [3] SUCCESS or [2] DISCARD)"
                return self._status_unlocked()
            if self._episode is not None:
                self._episode.boundary(snap, "hand_back")
            self._committed.clear()
            self._inflight = None
            self._last_cmd = snap["qpos"].copy()
            self._prev_cmd = snap["qpos"].copy()
            self._set_float(False)
            self._phase = "PRIMING"
            self._message = "Handing back to policy..."
            return self._status_unlocked()

    @rpc
    def stop_episode(self) -> LiveImitationStatus:
        """Stop the active episode and wait for ``mark_success()`` or ``mark_failure()``."""
        snap = self._snapshot()
        with self._state_lock:
            if self._phase not in ("POLICY", "PRIMING", "HUMAN", "REPLAY"):
                return self._status_unlocked()
            self._control.cancel_trajectory()
            self._set_float(False)
            if self._episode is not None and snap is not None:
                self._episode.finish(snap, interrupted=True)
            self._committed.clear()
            self._inflight = None
            self._phase = "STOPPED"
            self._message = "Episode stopped; mark success or failure"
            return self._status_unlocked()

    def _flush_pending_uploads_bg(self) -> None:
        while True:
            with self._state_lock:
                if not self._pending_uploads or self._phase in ("PRIMING", "POLICY", "REPLAY"):
                    return
                item = self._pending_uploads[0]
            try:
                self._maybe_reconnect_learner(force=True)
                if not self._client.connected:
                    with self._state_lock:
                        if self._phase == "READY":
                            self._message = (
                                f"Saved episode #{item.episode_number} locally "
                                f"({len(self._pending_uploads)} pending upload; learner offline)"
                            )
                    return
                item.attempted = True
                reply = self._client.upload_episode(
                    item.payload,
                    "success",
                    replay_of=item.replay_of,
                    upload_id=item.upload_id,
                )
                saved_file = str(reply.get("saved_file", "")) or None
            except Exception as exc:
                logger.warning(
                    "background episode upload failed; keeping pending copy",
                    episode=item.episode_number,
                    spool_path=str(item.spool_path) if item.spool_path is not None else None,
                    error=str(exc),
                )
                with self._state_lock:
                    if item.cancelled:
                        if self._pending_uploads and self._pending_uploads[0] is item:
                            self._pending_uploads.popleft()
                        if self._phase == "READY":
                            self._message = f"Cancelled upload #{item.episode_number} interrupted ({exc}); verify learner"
                        continue
                    if self._phase == "READY":
                        self._message = (
                            f"Episode #{item.episode_number} upload failed ({exc}); "
                            f"kept locally ({len(self._pending_uploads)} pending)"
                        )
                return

            with self._state_lock:
                was_cancelled = item.cancelled
                if self._pending_uploads and self._pending_uploads[0] is item:
                    self._pending_uploads.popleft()
                if item.spool_path is not None:
                    item.spool_path.unlink(missing_ok=True)
                if not was_cancelled:
                    for record in reversed(self._saved_history):
                        if record.pending is item:
                            record.remote_file = saved_file
                            record.pending = None
                            record.local_path = None
                            break
                    if self._phase == "READY":
                        pending_left = len(self._pending_uploads)
                        if pending_left:
                            self._message = (
                                f"Uploaded episode #{item.episode_number} ({item.rows} rows; "
                                f"{pending_left} pending)"
                            )
                        else:
                            self._message = (
                                f"Uploaded episode #{item.episode_number} ({item.rows} rows)"
                            )
            if was_cancelled and saved_file is not None:
                err_msg: str | None = None
                try:
                    rep = self._client.discard_last(expected_file=saved_file)
                    if rep.get("discarded") is None and "error" in rep:
                        err_msg = str(rep["error"])
                except Exception as exc:
                    err_msg = str(exc)
                if err_msg is not None:
                    logger.warning(
                        "cancelled upload discard failed", file=saved_file, error=err_msg
                    )
                    with self._state_lock:
                        self._saved_history.append(
                            _SavedEpisodeRecord(item.episode_number, item.is_full_demo, saved_file)
                        )
                        if self._phase == "READY":
                            self._message = f"Remote discard failed for {saved_file} ({err_msg})"

    def _rollback_last_demo_unlocked(self) -> None:
        if not self._demo_history:
            return
        self._demo_history.pop()
        if self._demo_history:
            prev_num, prev_acts, prev_ov = self._demo_history[-1]
            self._last_demo_number = prev_num
            self._last_demo_actions = list(prev_acts)
            self._last_demo_overlay = dict(prev_ov)
        else:
            self._last_demo_number = -1
            self._last_demo_actions = []
            self._last_demo_overlay = {}

    @rpc
    def mark_success(self) -> LiveImitationStatus:
        """Save and upload the completed episode to the learner as a success (non-blocking)."""
        snap = self._snapshot()
        with self._state_lock:
            if self._phase in ("POLICY", "PRIMING", "HUMAN", "REPLAY"):
                self._control.cancel_trajectory()
                if self._episode is not None and snap is not None:
                    self._episode.finish(snap, interrupted=True)
            self._set_float(False)
            ep = self._episode
            replay_of = self._replay_of
            self._committed.clear()
            self._inflight = None
            self._late_ticks = 0
            if ep is None or not ep.rows:
                self._episode = None
                self._phase = "READY"
                self._message = "Empty episode discarded"
                if self._client.connected:
                    self._schedule_pending_flush_unlocked()
                return self._status_unlocked()
            payload = ep.to_hdf5_bytes("success", replay_of=replay_of)
            upload_id = f"ep_{ep.number:06d}_{uuid.uuid4().hex[:12]}"
            spool_path = self._pending_dir / f"{upload_id}.hdf5"
            save_bytes_atomic(spool_path, payload)
            self._episode = None
            if len(payload) > MAX_EPISODE_BYTES:
                limit_mib = MAX_EPISODE_BYTES // (1024 * 1024)
                logger.warning(
                    "episode exceeds maximum upload limit; kept locally without queueing",
                    episode=ep.number,
                    payload_bytes=len(payload),
                    limit_bytes=MAX_EPISODE_BYTES,
                    spool_path=str(spool_path),
                )
                self._saved_history.append(
                    _SavedEpisodeRecord(
                        episode_number=ep.number,
                        is_full_demo=False,
                        remote_file=None,
                        pending=None,
                        local_path=spool_path,
                    )
                )
                self._phase = "READY"
                self._message = (
                    f"Episode #{ep.number} exceeds {limit_mib} MiB upload limit; "
                    f"saved locally at {spool_path.name}"
                )
                if self._client.connected:
                    self._schedule_pending_flush_unlocked()
                return self._status_unlocked()
            is_full_demo = replay_of < 0 and ep.human_fraction() >= 0.99
            if is_full_demo:
                self._last_demo_actions = [row["action"].copy() for row in ep.rows]
                self._last_demo_number = ep.number
                self._last_demo_overlay = dict(self._current_first_views)
                self._demo_history.append(
                    (ep.number, list(self._last_demo_actions), dict(self._last_demo_overlay))
                )
                if len(self._demo_history) > 32:
                    self._demo_history.pop(0)
            pending = _PendingUpload(
                episode_number=ep.number,
                rows=len(ep.rows),
                replay_of=replay_of,
                is_full_demo=is_full_demo,
                payload=payload,
                upload_id=upload_id,
                spool_path=spool_path,
            )
            self._pending_uploads.append(pending)
            self._saved_history.append(
                _SavedEpisodeRecord(
                    episode_number=ep.number,
                    is_full_demo=is_full_demo,
                    remote_file=None,
                    pending=pending,
                    local_path=spool_path,
                )
            )
            self._phase = "READY"
            self._schedule_pending_flush_unlocked()
            self._message = f"Uploading episode #{ep.number} ({len(ep.rows)} rows)..."
            return self._status_unlocked()

    @rpc
    def mark_failure(self) -> LiveImitationStatus:
        """Discard the active or stopped episode without uploading or counting it."""
        with self._state_lock:
            self._control.cancel_trajectory()
            self._set_float(False)
            self._episode = None
            self._committed.clear()
            self._inflight = None
            self._reset_deadline = self._reset_max_deadline = 0.0
            self._reset_target = None
            self._phase = "READY"
            self._message = "Episode failed and discarded"
            if self._client.connected:
                self._schedule_pending_flush_unlocked()
            return self._status_unlocked()

    def _drop_local_saved_unlocked(self, rec: _SavedEpisodeRecord) -> None:
        if rec.pending is not None:
            rec.pending.cancelled = True
            try:
                self._pending_uploads.remove(rec.pending)
            except ValueError:
                pass
            if rec.pending.spool_path is not None:
                rec.pending.spool_path.unlink(missing_ok=True)
        if rec.local_path is not None:
            rec.local_path.unlink(missing_ok=True)
        if rec.is_full_demo:
            self._rollback_last_demo_unlocked()

    @rpc
    def discard_last_saved(self) -> LiveImitationStatus:
        """Remove the most recently saved episode from pending storage or learner and roll back."""
        with self._state_lock:
            self._maybe_finish_reset_unlocked()
            if self._phase != "READY":
                raise RuntimeError(f"can only discard saved episodes in READY (now {self._phase})")
            fut = self._upload_future
        if fut is not None:
            try:
                fut.result(timeout=15.0)
            except Exception:
                pass

        with self._state_lock:
            if self._upload_future is not None and not self._upload_future.done():
                self._message = "Upload still in flight; retry discard once upload finishes"
                return self._status_unlocked()
            expected_file: str | None = None
            expected_upload_id: str | None = None
            if self._saved_history:
                latest = self._saved_history[-1]
                if latest.remote_file is None:
                    if latest.pending is None or not latest.pending.attempted:
                        self._drop_local_saved_unlocked(self._saved_history.pop())
                        self._message = f"Discarded local episode #{latest.episode_number}"
                        return self._status_unlocked()
                    expected_upload_id = latest.pending.upload_id
                else:
                    expected_file = latest.remote_file

        self._maybe_reconnect_learner(force=True)
        if not self._client.connected:
            with self._state_lock:
                self._message = "Learner offline; cannot discard remote episode"
                return self._status_unlocked()
        try:
            reply = self._client.discard_last(
                expected_file=expected_file, expected_upload_id=expected_upload_id
            )
        except Exception as exc:
            with self._state_lock:
                self._message = f"Remote discard failed ({exc}); kept pending retry"
                return self._status_unlocked()
        discarded_val = reply.get("discarded")
        discarded_file = str(discarded_val) if discarded_val is not None else None
        discard_error = str(reply["error"]) if "error" in reply else None
        remaining = int(reply.get("episodes", 0))

        with self._state_lock:
            if discard_error is not None and discarded_file is None:
                self._message = f"Undo refused: {discard_error}"
            elif expected_upload_id is not None or discarded_file is not None:
                top = self._saved_history[-1] if self._saved_history else None
                matches = top is not None and (
                    (top.pending is not None and top.pending.upload_id == expected_upload_id)
                    if expected_upload_id is not None
                    else top.remote_file == discarded_file
                )
                if matches:
                    popped = self._saved_history.pop()
                    self._drop_local_saved_unlocked(popped)
                    self._message = (
                        f"Discarded saved {discarded_file} ({remaining} saved)"
                        if discarded_file is not None
                        else f"Discarded local episode #{popped.episode_number}"
                    )
                elif discarded_file is not None:
                    self._message = f"Discarded saved {discarded_file} ({remaining} saved)"
            else:
                self._message = "No saved episodes to discard"
            return self._status_unlocked()

    @rpc
    def replay_last(self) -> LiveImitationStatus:
        """Replay the last full human demonstration hands-free to record clean no-hand frames."""
        snap = self._snapshot()
        if snap is None:
            raise RuntimeError("observations not ready for replay")
        with self._state_lock:
            self._maybe_finish_reset_unlocked()
            if self._phase != "READY":
                raise RuntimeError(f"cannot start replay in phase {self._phase}")
            if not self._last_demo_actions:
                raise RuntimeError("no recorded human demonstration available to replay")
            self._set_float(False)
            self._episode_counter += 1
            self._episode = EpisodeRecorder(self._episode_counter, self.config.rate)
            self._replay_idx = 0
            self._replay_of = self._last_demo_number
            self._replay_aligned = self._replay_align_sent = False
            self._replay_align_deadline = 0.0
            self._last_cmd = snap["qpos"].copy()
            self._phase = "REPLAY"
            self._message = f"Replaying demo #{self._last_demo_number} hands-free"
            return self._status_unlocked()

    @rpc
    def save_reset_pose(self) -> LiveImitationStatus:
        """Record the arm's current joint positions as the task reset pose."""
        snap = self._snapshot()
        if snap is None:
            raise RuntimeError("observations not ready")
        with self._state_lock:
            self._reset_pose = np.asarray(self._clamp_qpos(snap["qpos"]), dtype=np.float32)
            self._message = "Saved current joint pose as reset pose"
            status = self._status_unlocked()
        if self.config.task_config_path:
            try:
                self.save_task_config()
            except Exception as exc:
                logger.warning("failed to persist reset pose", error=str(exc))
        return status

    @rpc
    def go_reset(self) -> LiveImitationStatus:
        """Smoothly command the arm to the configured reset pose via the coordinator."""
        snap = self._snapshot()
        if snap is None:
            raise RuntimeError("observations not ready")
        with self._state_lock:
            self._maybe_finish_reset_unlocked()
            if self._phase not in ("READY", "STOPPED"):
                raise RuntimeError(f"cannot reset while in phase {self._phase}")
            if self._reset_pose is None:
                raise RuntimeError("no reset_pose configured; press 'z' to save reset pose first")
            prev_phase = self._phase
            self._set_float(False)
            start_q = self._sanitize_start_qpos(snap["qpos"])
            target_q = self._clamp_qpos(self._reset_pose)
            max_delta = max(
                (abs(cur - tgt) for cur, tgt in zip(start_q, target_q, strict=True)), default=0.0
            )
            duration_s = max(float(self.config.reset_duration_s), max_delta / 0.8)
            traj = JointTrajectory(
                joint_names=list(self.config.joint_names),
                points=[
                    TrajectoryPoint(time_from_start=0.0, positions=start_q),
                    TrajectoryPoint(time_from_start=duration_s, positions=target_q),
                ],
            )
            result = self._control.execute_trajectory(traj)
            if result.status != TrajectoryExecutionStatus.ACCEPTED:
                self._phase = prev_phase
                self._message = f"Reset rejected ({result.status.name})"
                raise RuntimeError(
                    f"reset trajectory rejected: {result.status.name} {result.message}".strip()
                )
            now = time.monotonic()
            self._phase_after_reset = prev_phase
            self._reset_deadline = now + duration_s
            self._reset_max_deadline = now + duration_s + max(0.5, duration_s)
            self._reset_target = np.asarray(target_q, dtype=np.float32)
            self._phase = "MOVING"
            self._message = "Moving to reset pose"
            return self._status_unlocked()

    @rpc
    def set_crop(self, camera: str, crop_x: int, crop_y: int, size: int) -> LiveImitationStatus:
        """Set square crop ``(crop_x, crop_y, size)`` for ``camera`` ('external' or 'wrist')."""
        if camera not in self.config.cameras:
            raise ValueError(f"camera {camera!r} not in configured cameras {self.config.cameras}")
        with self._state_lock:
            self._crops[camera] = (int(crop_x), int(crop_y), int(size))
            self._message = f"Updated crop for {camera}: {(crop_x, crop_y, size)}"
            return self._status_unlocked()

    @rpc
    def adjust_crop(
        self, camera: str, dx: int = 0, dy: int = 0, dsize: int = 0
    ) -> LiveImitationStatus:
        """Nudge or resize the square crop box of ``camera`` within its raw frame dimensions."""
        if camera not in self.config.cameras:
            raise ValueError(f"camera {camera!r} not in configured cameras {self.config.cameras}")
        with self._obs_lock:
            entry = self._images.get(camera)
            if entry is None:
                raise RuntimeError(f"camera {camera!r} has no frame yet")
            height, width = entry[1].shape[:2]
        with self._state_lock:
            cur = self._crops.get(camera)
            if cur is None:
                side = min(height, width)
                cx, cy, size = (width - side) // 2, (height - side) // 2, side
            else:
                cx, cy, size = cur
            new_size = max(64, min(min(height, width), size + int(dsize)))
            # Keep crop centered when zooming.
            cx = cx - (new_size - size) // 2 + int(dx)
            cy = cy - (new_size - size) // 2 + int(dy)
            cx = max(0, min(width - new_size, cx))
            cy = max(0, min(height - new_size, cy))
            self._crops[camera] = (cx, cy, new_size)
            self._message = f"{camera} crop: x={cx} y={cy} size={new_size}"
            return self._status_unlocked()

    @rpc
    def set_float_preview(self, enabled: bool) -> LiveImitationStatus:
        """Toggle 0-grav float during setup (only allowed in READY phase)."""
        with self._state_lock:
            self._maybe_finish_reset_unlocked()
            if self._phase != "READY":
                raise RuntimeError(f"cannot toggle setup float in phase {self._phase}")
            if enabled and self._gravity_float is None:
                raise RuntimeError(
                    "zero-gravity hand-guiding is unavailable (connected arm does not expose GravityFloatSpec)"
                )
            self._set_float(bool(enabled))
            self._message = (
                "0-grav positioning active" if self._floating else "Arm holding position"
            )
            return self._status_unlocked()

    @rpc
    def save_task_config(self, path: str | None = None) -> str:
        """Persist reset pose and camera crops to the configured task_config_path JSON."""
        if not self.config.task_config_path:
            raise ValueError("task_config_path must be configured to save task config")
        configured = Path(self.config.task_config_path).expanduser().resolve()
        if path is not None:
            target = Path(path).expanduser().resolve()
            if target != configured:
                raise ValueError("save_task_config path must match configured task_config_path")
        else:
            target = configured
        target.parent.mkdir(parents=True, exist_ok=True)
        with self._state_lock:
            data = {
                "joint_names": list(self.config.joint_names),
                "cameras": list(self.config.cameras),
                "reset_pose": self._reset_pose.tolist() if self._reset_pose is not None else None,
                "crops": {cam_name: list(bounds) for cam_name, bounds in self._crops.items()},
            }
        target.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
        return str(target)

    @rpc
    def get_setup_preview_jpeg(self, selected_camera: str = "", size: int = 384) -> bytes:
        """Return JPEG bytes of full uncropped camera views with live square crop boxes overlaid."""
        with self._obs_lock:
            raw_frames = {
                cam: self._images[cam][1].copy()
                for cam in self.config.cameras
                if cam in self._images
            }
        with self._state_lock:
            crops = dict(self._crops)
        return render_setup_preview_jpeg(
            self.config.cameras, raw_frames, crops, selected_camera=selected_camera, size=size
        )

    @rpc
    def get_preview_jpeg(self, size: int = 384, overlay: bool = True) -> bytes:
        """Return JPEG bytes of the side-by-side cropped camera views the policy observes.

        When ``overlay`` is enabled and a human demonstration is available for replay,
        the first frame of that demonstration is blended at 50% over the live views
        in ``READY``, ``REPLAY``, and replay ``STOPPED`` phases to help align objects.
        """
        with self._obs_lock:
            raw_frames = {
                cam: self._images[cam][1].copy()
                for cam in self.config.cameras
                if cam in self._images
            }
        with self._state_lock:
            crops = dict(self._crops)
            show_overlay = (
                bool(overlay)
                and bool(self._last_demo_overlay)
                and (
                    self._phase in ("READY", "REPLAY")
                    or (self._phase == "STOPPED" and self._replay_of >= 0)
                )
            )
            overlay_frames = dict(self._last_demo_overlay) if show_overlay else {}
        return render_preview_jpeg(
            self.config.cameras, raw_frames, crops, overlay_frames, size=size
        )

    def _send_target(
        self,
        current: NDArray[Any] | Sequence[float],
        target: NDArray[Any] | Sequence[float],
        *,
        duration_s: float | None = None,
    ) -> NDArray[np.float32] | None:
        duration = (
            duration_s
            if duration_s is not None
            else max(self.config.goal_time / self.config.rate, 1.0 / self.config.rate)
        )
        start_q = self._sanitize_start_qpos(np.asarray(current, dtype=np.float32))
        tgt_clamped = self._clamp_qpos(np.asarray(target, dtype=np.float32))
        traj = JointTrajectory(
            joint_names=list(self.config.joint_names),
            points=[
                TrajectoryPoint(time_from_start=0.0, positions=start_q),
                TrajectoryPoint(time_from_start=duration, positions=tgt_clamped),
            ],
        )
        result = self._control.execute_trajectory(traj)
        if result.status != TrajectoryExecutionStatus.ACCEPTED:
            logger.warning(
                "live imitation trajectory rejected by coordinator",
                status=result.status.name,
                message=result.message,
            )
            return None
        return np.asarray(tgt_clamped, dtype=np.float32)

    def _request_chunk(self, snap: dict[str, Any], delay: int) -> None:
        if self._inflight is not None:
            return
        self._req_id += 1
        req_id = self._req_id
        if len(self._committed) >= 2:
            anchor = self._committed[-1]
            prev = self._committed[-2]
        elif len(self._committed) == 1:
            anchor = self._committed[-1]
            prev = self._last_cmd if self._last_cmd is not None else snap["qpos"]
        else:
            anchor = self._last_cmd if self._last_cmd is not None else snap["qpos"]
            prev = self._prev_cmd if self._prev_cmd is not None else snap["qpos"]
        velocity = ((anchor - prev) * self.config.rate).astype(np.float32)
        arrays: dict[str, NDArray[Any]] = {
            "images": snap["image"],
            "qpos": snap["qpos"],
            "anchor": anchor.astype(np.float32),
            "start": anchor.astype(np.float32),
            "velocity": velocity,
        }
        self._inflight_id = req_id
        self._inflight_sent = time.perf_counter()
        self._inflight_start = anchor.astype(np.float64)
        self._inflight_vel = velocity.astype(np.float64)
        self._inflight = self._pool.submit(
            self._client.infer, req_id, delay, self.config.smoothing, arrays
        )

    def _fallback_to_human_unlocked(self, snap: dict[str, Any] | None, reason: str) -> None:
        self._control.cancel_trajectory()
        self._committed.clear()
        self._inflight = None
        if self._episode is not None and snap is not None:
            self._episode.boundary(snap, "fallback_human")
        self._set_float(True)
        self._phase = "HUMAN"
        self._message = reason

    def _poll_inflight(self, snap: dict[str, Any] | None = None) -> bool:
        if self._inflight is None or not self._inflight.done():
            return False
        fut = self._inflight
        expected_id = self._inflight_id
        start = self._inflight_start
        vel = self._inflight_vel
        self._inflight = None
        try:
            actions, reply = fut.result()
        except Exception as exc:
            logger.warning("live policy inference failed; falling back to human", error=str(exc))
            self._fallback_to_human_unlocked(snap, f"Inference error ({exc}); switched to HUMAN")
            return False
        if "id" in reply and int(reply["id"]) != expected_id:
            return False
        self._latencies.append((time.perf_counter() - self._inflight_sent) * 1000.0)
        cand = np.asarray(actions, dtype=np.float64)
        spec = self._build_hello()
        bounds = np.asarray(spec["bounds"], dtype=np.float64)
        step = np.asarray(spec["step"], dtype=np.float64)
        accel_limits = np.asarray(spec["accel_limits"], dtype=np.float64)
        if far_outside(cand, bounds).any():
            logger.warning("policy chunk rejected (far outside bounds); falling back to human")
            self._fallback_to_human_unlocked(
                snap, "Chunk rejected (out of bounds); switched to HUMAN"
            )
            return False
        if start is not None and vel is not None:
            constrained = constrain_chunk(cand, start, bounds, step)
            ratio = acceleration_ratio(constrained, start, vel, self.config.rate, accel_limits)
            if ratio > 1.0 + 1e-6:
                logger.warning(
                    "policy chunk rejected (acceleration limit); falling back to human",
                    ratio=round(ratio, 3),
                )
                self._fallback_to_human_unlocked(
                    snap, f"Chunk rejected (accel {ratio:.2f}x); switched to HUMAN"
                )
                return False
            cand = constrained
        for row in cand:
            self._committed.append(np.asarray(row, dtype=np.float32))
        return True

    def _abort_replay_unlocked(self, reason: str) -> None:
        self._control.cancel_trajectory()
        self._committed.clear()
        self._inflight = None
        self._episode = None
        self._replay_of = -1
        self._replay_aligned = self._replay_align_sent = False
        self._replay_align_deadline = 0.0
        self._phase = "READY"
        self._message = reason
        if self._client.connected:
            self._schedule_pending_flush_unlocked()

    def _align_replay_start_unlocked(self, snap: dict[str, Any]) -> bool:
        if not self._last_demo_actions:
            return True
        first_tgt = np.asarray(self._clamp_qpos(self._last_demo_actions[0]), dtype=np.float32)
        max_delta = float(np.max(np.abs(snap["qpos"] - first_tgt)))
        if max_delta <= 0.08:
            self._replay_aligned = True
            self._replay_align_sent = False
            self._replay_align_deadline = 0.0
            self._message = f"Replaying demo #{self._replay_of} hands-free"
            return True
        now = time.monotonic()
        if not self._replay_align_sent:
            if (
                self._send_target(snap["qpos"], first_tgt, duration_s=max(0.1, max_delta / 0.8))
                is None
            ):
                self._abort_replay_unlocked("Replay aborted: coordinator rejected trajectory")
                return False
            self._replay_align_sent = True
            self._replay_align_deadline = now + max(2.0, max_delta / 0.5) + 1.0
            self._message = "Aligning to demo start pose..."
        elif now >= self._replay_align_deadline:
            self._abort_replay_unlocked("Replay aborted: timed out reaching demo start pose")
        return False

    def _tick(self) -> None:
        snap = self._snapshot()
        with self._state_lock:
            self._maybe_finish_reset_unlocked()
            if snap is None:
                stale_policy = self._phase == "POLICY" or (
                    self._phase == "PRIMING"
                    and (bool(self._committed) or self._inflight is not None)
                )
                if stale_policy or self._phase == "REPLAY":
                    self._control.cancel_trajectory()
                    self._committed.clear()
                    cancel_inflight = getattr(self._inflight, "cancel", None)
                    if callable(cancel_inflight):
                        cancel_inflight()
                    self._inflight = None
                    self._last_cmd = self._prev_cmd = None
                    if self._episode is not None:
                        self._episode.pending = None
                        self._episode.segment += 1
                    if stale_policy:
                        self._late_ticks = 0
                        self._phase = "PRIMING"
                        self._message = "Observations stale; waiting to re-prime policy"
                    else:
                        self._phase = "STOPPED"
                        self._message = "Replay stopped: observations stale"
                return
            phase = self._phase
            ep = self._episode
            if phase == "HUMAN" and ep is not None:
                ep.finish(snap)
                ep.begin(snap, "human")
                self._last_cmd = snap["qpos"].copy()
            elif phase == "REPLAY" and ep is not None:
                if not self._replay_aligned and not self._align_replay_start_unlocked(snap):
                    return
                ep.finish(snap)
                if self._replay_idx >= len(self._last_demo_actions):
                    self._phase = "STOPPED"
                    self._message = "Replay complete; mark success or failure"
                    return
                cmd = self._last_demo_actions[self._replay_idx]
                sent_cmd = self._send_target(snap["qpos"], cmd)
                if sent_cmd is None:
                    logger.warning(
                        "aborting replay after coordinator rejected trajectory",
                        replay_idx=self._replay_idx,
                    )
                    self._abort_replay_unlocked("Replay aborted: coordinator rejected trajectory")
                    return
                self._replay_idx += 1
                ep.begin(snap, "replay", command=sent_cmd)
                self._last_cmd = sent_cmd.copy()
            elif phase == "PRIMING":
                uploading = self._upload_future is not None and not self._upload_future.done()
                if not uploading and self._inflight is None and not self._committed:
                    self._request_chunk(snap, delay=0)
                if self._poll_inflight(snap) and self._phase == "PRIMING" and self._committed:
                    self._late_ticks = 0
                    self._phase = "POLICY"
                    self._message = "Policy active"
            elif phase == "POLICY" and ep is not None:
                self._poll_inflight(snap)
                if self._phase != "POLICY":
                    return
                ep.finish(snap)
                if not self._committed:
                    if (
                        self._inflight is not None
                        and self._late_ticks < 2
                        and self._last_cmd is not None
                    ):
                        sent_cmd = self._send_target(snap["qpos"], self._last_cmd)
                        if sent_cmd is None:
                            self._fallback_to_human_unlocked(
                                snap, "Trajectory rejected by coordinator; switched to HUMAN"
                            )
                            return
                        self._late_ticks += 1
                        ep.begin(snap, "policy", command=sent_cmd, plan=self._inflight_id)
                        self._prev_cmd = self._last_cmd
                        self._last_cmd = sent_cmd.copy()
                        return
                    self._fallback_to_human_unlocked(snap, "Chunk queue drained; switched to HUMAN")
                    return
                self._late_ticks = 0
                next_cmd = self._committed[0]
                sent_cmd = self._send_target(snap["qpos"], next_cmd)
                if sent_cmd is None:
                    self._fallback_to_human_unlocked(
                        snap, "Trajectory rejected by coordinator; switched to HUMAN"
                    )
                    return
                # Prefetch BEFORE popping so delay == len(self._committed) aligns the next chunk
                # right after the command about to be executed (zero overlap, exact 1x velocity).
                if self._prefetch > 0 and len(self._committed) <= self._prefetch:
                    self._request_chunk(snap, delay=len(self._committed))
                self._committed.popleft()
                ep.begin(snap, "policy", command=sent_cmd, plan=self._inflight_id)
                self._prev_cmd = self._last_cmd
                self._last_cmd = sent_cmd.copy()
                if self._prefetch == 0 and not self._committed:
                    self._request_chunk(snap, delay=0)

    def _control_loop(self) -> None:
        period = 1.0 / self.config.rate
        next_due = time.monotonic()
        while not self._stop_event.is_set():
            now = time.monotonic()
            if now < next_due:
                self._stop_event.wait(next_due - now)
                continue
            next_due = max(next_due + period, time.monotonic())
            try:
                self._tick()
            except Exception as exc:
                logger.warning("live imitation tick failed", error=str(exc))
