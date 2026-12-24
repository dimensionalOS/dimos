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

"""Live graph builder: Image, pose, and compact depth into retrieval_index.v1."""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
import json
from pathlib import Path
import threading
import time
from typing import Any

import numpy as np
from numpy.typing import NDArray
from reactivex.disposable import Disposable

from dimos.agents.graph.captions import caption_keyframe, openai_api_key
from dimos.agents.graph.enrich import CaptionFn, enrich_index
from dimos.agents.graph.index import GraphIndex
from dimos.agents.graph.memory_store import (
    jpeg_frame_ids,
    load_memory,
    resolve_memory_dir,
    save_memory,
)
from dimos.agents.graph.observation import (
    GraphObservation,
    compose_pose,
    intrinsic_from_camera_info,
    optical_mount,
    pose_from_odom,
    sparsify_depth,
)
from dimos.agents.graph.segment import (
    DEFAULT_SEGMENTER_BACKEND,
    GraphSegmenter,
    OneFormerSegmenter,
    complete_detections,
    load_segmenter,
)
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

_PAIR_TOL_S = 0.05
_DEPTH_TS_TOL_S = 1e-6
_DEPTH_WAIT_S = 0.5
_POSE_RECV_TOL_S = 1.0
_POSE_DUP_TS_S = 1e-6
_POSE_RESET_S = 5.0
_BUFFER_LIMIT = 400
_BUFFER_MAX_AGE_S = 2.0
_ENRICH_INTERVAL_S = 2.0
_ENRICH_CAPTION_BATCH = 4
_ENRICH_SHUTDOWN_S = 3.0
_INGEST_JOIN_S = 4.0
_ENRICH_JOIN_S = 4.0
_SEGMENTER_OFF = frozenset({"", "none", "off", "disabled"})


class LiveGraphBuilderConfig(ModuleConfig):
    sparse_stride: int = 8
    live_wait_s: float = 2.0
    keyframe_min_dt: float = 0.0
    max_frames: int = 400
    segment: bool = True
    # Pluggable backend name: "oneformer" (default), "none", or a registered id.
    segmenter_backend: str = DEFAULT_SEGMENTER_BACKEND
    persist: bool = True
    memory_dir: str | None = None
    # Run key for the default memory bank when memory_dir is unset.
    memory_scope: str | None = None
    enrich: bool = True
    enrich_captions: bool = True
    enrich_rooms_backend: str = "stream"
    # Live M20 pose is the body. Optical pose is already in the camera frame.
    pose_is_optical: bool = False
    camera_xyz: tuple[float, float, float] = (0.37646, 0.0, 0.03738)
    camera_base_frame: str = "base_link"
    camera_optical_frame: str = "front_camera_optical"


class LiveGraphBuilder(Module):
    """Subscribe to color, pose, and compact depth, then keep a retrieval index.

    Raw lidar is not an input. Compact geometry is a sparse depth ``Image``.
    RGB plus that depth cannot name objects, so a configurable offboard
    segmenter (default OneFormer) labels each keyframe.
    """

    config: LiveGraphBuilderConfig

    color_image: In[Image]
    odom: In[PoseStamped]
    slam_odom: In[Odometry]
    sparse_depth: In[Image]
    projection_pose: In[PoseStamped]
    color_camera_info: In[CameraInfo]
    depth_camera_info: In[CameraInfo]
    tf: In[TFMessage]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._index = GraphIndex(
            max_frames=self.config.max_frames,
            source={"kind": "m20-graph-agent", "mode": "live"},
        )
        self._lock = threading.Lock()
        self._colors: deque[tuple[float, Image, PoseStamped | None]] = deque(maxlen=_BUFFER_LIMIT)
        self._poses: deque[tuple[float, PoseStamped]] = deque(maxlen=_BUFFER_LIMIT)
        self._depths: deque[tuple[float, Image]] = deque(maxlen=_BUFFER_LIMIT)
        self._projection_poses: deque[tuple[float, PoseStamped]] = deque(maxlen=_BUFFER_LIMIT)
        self._persist_closed = False
        self._shutdown_complete = False
        self._color_infos: deque[tuple[float, CameraInfo]] = deque(maxlen=_BUFFER_LIMIT)
        self._depth_infos: deque[tuple[float, CameraInfo]] = deque(maxlen=_BUFFER_LIMIT)
        self._latest_color_k: NDArray[np.float64] | None = None
        self._latest_depth_k: NDArray[np.float64] | None = None
        self._frame_id = 0
        self._last_keyframe_t = 0.0
        self._saw_live = threading.Event()
        self._stop = threading.Event()
        self._work = threading.Event()
        self._ingest_thread: threading.Thread | None = None
        self._segmenter: GraphSegmenter | None = None
        self._segmenter_ready = False
        self._memory_dir = resolve_memory_dir(
            self.config.memory_dir,
            scope=self._memory_scope(),
        )
        self._enrich_thread: threading.Thread | None = None
        self._idle_thread: threading.Thread | None = None
        self._enriched = False
        self._enrich_lock = threading.Lock()
        self._last_enrich: dict[str, Any] = {}
        self._ready = threading.Event()
        self._camera_mount = optical_mount(self.config.camera_xyz)
        self._restore_failed = False
        self._restore_completed = False
        self._restore_loaded = False
        self._latest_pose: PoseStamped | None = None
        self._rollback_pose: PoseStamped | None = None
        self._ingest_generation = 0
        self._last_ingest_mono = 0.0
        self._last_enrich_mono = 0.0

    @rpc
    def start(self) -> None:
        super().start()
        self.restore_memory()
        self._prepare_segmenter()
        self.register_disposable(Disposable(self.color_image.subscribe(self._on_color)))
        self.register_disposable(Disposable(self.odom.subscribe(self._on_odom)))
        self.register_disposable(Disposable(self.slam_odom.subscribe(self._on_slam_odom)))
        self.register_disposable(Disposable(self.sparse_depth.subscribe(self._on_depth)))
        self.register_disposable(
            Disposable(self.projection_pose.subscribe(self._on_projection_pose))
        )
        self.register_disposable(
            Disposable(self.color_camera_info.subscribe(self._on_color_camera_info))
        )
        self.register_disposable(
            Disposable(self.depth_camera_info.subscribe(self._on_depth_camera_info))
        )
        self._ingest_thread = threading.Thread(
            target=self._ingest_loop,
            name="graph-ingest",
            daemon=True,
        )
        self._ingest_thread.start()
        self._idle_thread = threading.Thread(
            target=self._log_if_idle,
            name="graph-idle-log",
            daemon=True,
        )
        self._idle_thread.start()
        if self.config.enrich:
            self._enrich_thread = threading.Thread(
                target=self._enrich_watchdog,
                name="graph-enrich",
                daemon=True,
            )
            self._enrich_thread.start()
        self._ready.set()

    @rpc
    def stop(self) -> None:
        if self._shutdown_complete:
            super().stop()
            return
        self._ready.clear()
        self._stop.set()
        self._work.set()
        idle = self._idle_thread
        if idle is not None:
            idle.join(timeout=2.0)
        ingest = self._ingest_thread
        if ingest is not None:
            ingest.join(timeout=_INGEST_JOIN_S)
        enrich = self._enrich_thread
        if enrich is not None:
            enrich.join(timeout=_ENRICH_JOIN_S)
        ingest_alive = ingest is not None and ingest.is_alive()
        stop_error: Exception | None = None
        try:
            if (
                self.config.enrich
                and self._index.has_frames()
                and not self._enriched
                and (enrich is None or not enrich.is_alive())
                and not ingest_alive
            ):
                self._run_enrich(shutdown=True)
            self._persist_closed = True
            if ingest_alive:
                logger.warning("graph ingest still running after stop; skip concurrent persist")
            elif self._restore_loaded or self._index.has_frames():
                self._persist(force=True)
        except Exception as exc:
            stop_error = exc
        finally:
            if stop_error is None:
                self._shutdown_complete = True
            super().stop()
        if stop_error is not None:
            raise stop_error

    @rpc
    def index_snapshot(self) -> str:
        """Current retrieval_index.v1 JSON."""
        return self._index.snapshot_json()

    @rpc
    def frame_jpeg_b64(self, frame_id: int) -> str:
        """Stored RGB JPEG for one keyframe, or empty when the frame has no pixels."""
        return self._index.frame_jpeg_b64(frame_id)

    def restore_memory(self) -> bool:
        """Reload the persisted memory bank, if one exists."""
        if not self.config.persist:
            self._restore_completed = True
            return False
        try:
            loaded = load_memory(self._index, self._memory_dir)
        except Exception:
            self._restore_failed = True
            logger.exception("graph memory reload failed from %s", self._memory_dir)
            return False
        self._restore_completed = True
        if loaded:
            self._restore_loaded = True
            self._frame_id = self._next_live_frame_id()
            self._index.mark_restored()
            self._last_ingest_mono = time.monotonic()
            logger.info("graph memory reloaded from %s", self._memory_dir)
            if self.config.enrich and self._index.needs_enrichment(
                captions=self.config.enrich_captions,
                rooms=self._rooms_enabled(),
            ):
                logger.info("graph memory needs enrichment after reload")
        else:
            leftover_ids = jpeg_frame_ids(self._memory_dir)
            if leftover_ids:
                self._frame_id = max(leftover_ids) + 1
                logger.warning(
                    "graph memory index missing at %s; keeping existing jpegs",
                    self._memory_dir,
                )
            else:
                logger.info("graph memory empty or missing at %s", self._memory_dir)
        return loaded

    def persist_memory(self) -> Path | None:
        """Write the current memory bank to disk."""
        return self._persist()

    @rpc
    def enrich_memory(self) -> str:
        """Fill rooms, captions, and relations from the current index snapshot."""
        return self._run_enrich(shutdown=False)

    def _run_enrich(self, *, shutdown: bool) -> str:
        if not self.config.enrich:
            return json_dumps({"ran": False, "reason": "enrich_disabled"})
        with self._enrich_lock:
            rooms_backend = (self.config.enrich_rooms_backend or "stream").strip().lower()
            if rooms_backend not in {"stream", "skip"}:
                rooms_backend = "stream"
            generation = self._ingest_generation
            captions_enabled = self.config.enrich_captions and (shutdown or not self._stop.is_set())
            rooms_enabled = rooms_backend != "skip"
            captions_only = (
                captions_enabled
                and not self._index.needs_enrichment(captions=False, rooms=rooms_enabled)
                and self._index.needs_enrichment(captions=True, rooms=rooms_enabled)
            )
            caption_fn = None
            should_stop = self._stop.is_set
            skip_trim_victim = self._trim_victim_pending(shutdown=shutdown)
            if shutdown:
                shutdown_deadline = time.monotonic() + _ENRICH_SHUTDOWN_S
                should_stop = self._shutdown_stopped(shutdown_deadline)
                if captions_enabled:
                    try:
                        caption_key = openai_api_key()
                    except (OSError, UnicodeDecodeError):
                        logger.warning("graph caption key lookup failed during shutdown")
                        caption_key = None
                    if caption_key:
                        caption_fn = self._shutdown_caption(shutdown_deadline)
            summary = enrich_index(
                self._index,
                caption_fn=caption_fn,
                captions=captions_enabled,
                rooms=rooms_enabled and not captions_only,
                rooms_backend=rooms_backend,  # type: ignore[arg-type]
                relations=not captions_only,
                max_captions=_ENRICH_CAPTION_BATCH,
                should_stop=should_stop,
                skip_trim_victim=skip_trim_victim,
            )
            self._last_enrich = summary
            self._last_enrich_mono = time.monotonic()
            captions = summary.get("captions") or {}
            if captions.get("reason") == "missing_openai_api_key":
                self._index.mark_captions_unavailable()
            if self._ingest_generation == generation and not self._index.needs_enrichment(
                captions=self.config.enrich_captions,
                rooms=self._rooms_enabled(),
            ):
                self._enriched = True
            else:
                self._enriched = False
            self._persist()
            rooms = summary.get("rooms") or {}
            if rooms.get("ran") is False:
                logger.info(
                    "graph room enrich skipped: %s",
                    rooms.get("reason") or "unknown",
                )
            logger.info(
                "graph enrich rooms=%s captions=%s relations=%s",
                rooms.get("n_objects"),
                (summary.get("captions") or {}).get("n_captions"),
                (summary.get("relations") or {}).get("n_edges"),
            )
            return json_dumps(summary)

    @rpc
    def enrich_status(self) -> str:
        """Last enrich summary, or empty when enrich has not run."""
        return json_dumps(self._last_enrich)

    @rpc
    def ready(self) -> bool:
        """True after subscriptions are registered and the builder can accept frames."""
        return self._ready.is_set()

    @rpc
    def ingest_observation(self, observation: GraphObservation) -> None:
        """Add one live keyframe to the retrieval index."""
        if self._stop.is_set():
            return
        if self._index.has_time(observation.t) or self._index.has_frame(int(observation.frame_id)):
            return
        has_centers = any(det.center is not None for det in observation.detections)
        if observation.color is None and not has_centers:
            logger.warning("graph ingest skipped frame %s: missing color", observation.frame_id)
            return
        if observation.pose is None and observation.sparse_depth is not None and not has_centers:
            logger.warning(
                "graph ingest skipped frame %s: missing pose for depth lift",
                observation.frame_id,
            )
            return
        if (
            observation.sparse_depth is None
            and not has_centers
            and observation.color is not None
            and self.config.segment
        ):
            logger.info(
                "graph ingest frame %s without depth; centers may stay empty",
                observation.frame_id,
            )
        if observation.sparse_depth is None and observation.color is None and not has_centers:
            logger.warning(
                "graph ingest skipped frame %s: missing depth, color, and detections",
                observation.frame_id,
            )
            return
        if observation.sparse_depth is not None and self.config.sparse_stride > 1:
            observation.sparse_depth = sparsify_depth(
                observation.sparse_depth, self.config.sparse_stride
            )
        if observation.color_intrinsic is None:
            observation.color_intrinsic = self._latest_color_k
        if observation.depth_intrinsic is None:
            observation.depth_intrinsic = self._latest_depth_k
        observation.detections = complete_detections(
            observation.color,
            observation.detections,
            self._labels(),
        )
        if self._stop.is_set():
            return
        self._index.ingest_observation(observation)
        with self._lock:
            self._frame_id = max(self._frame_id, int(observation.frame_id) + 1)
        self._ingest_generation += 1
        self._last_ingest_mono = time.monotonic()
        self._enriched = False
        if self._stop.is_set():
            return
        self._persist()

    def set_segmenter(self, segmenter: GraphSegmenter | None) -> None:
        """Inject an offboard labeler. Tests use this instead of loading OneFormer."""
        self._segmenter = segmenter
        self._segmenter_ready = True

    def process_pending(self) -> int:
        """Pair buffered stream samples and ingest ready keyframes."""
        if self._stop.is_set():
            return 0
        processed = 0
        while not self._stop.is_set():
            with self._lock:
                colors_before = len(self._colors)
            observation = self._pop_ready_observation()
            if observation is None:
                with self._lock:
                    dropped = len(self._colors) < colors_before
                if dropped:
                    continue
                return processed
            min_dt = self.config.keyframe_min_dt
            if (
                min_dt > 0
                and self._last_keyframe_t
                and (observation.t - self._last_keyframe_t) < min_dt
            ):
                continue
            self._last_keyframe_t = observation.t
            self.ingest_observation(observation)
            processed += 1
        return processed

    def _prepare_segmenter(self) -> None:
        backend = (self.config.segmenter_backend or "").strip().lower()
        if not self.config.segment or backend in _SEGMENTER_OFF:
            self._segmenter = None
            self._segmenter_ready = True
            return
        if self._segmenter is None:
            labels = self._labels()
        else:
            labels = self._segmenter
        if labels is None:
            raise RuntimeError(
                "graph segmenter "
                f"{self.config.segmenter_backend!r} is unavailable; install torch and "
                "transformers with `uv sync` in a checkout, or "
                "`uv sync --package dimos-agents --extra graph --inexact`, "
                "or set segmenter_backend to none"
            )
        if isinstance(labels, OneFormerSegmenter):
            labels.ensure_loaded()

    def _on_color(self, image: Image) -> None:
        if self._stop.is_set():
            return
        with self._lock:
            bound_pose = self._latest_pose
            self._colors.append((time.monotonic(), image, bound_pose))
            self._drop_stale_locked()
        self._saw_live.set()
        self._work.set()

    def _on_odom(self, pose: PoseStamped) -> None:
        if self._stop.is_set():
            return
        with self._lock:
            self._store_pose_locked(self._optical_pose(pose))
        self._work.set()

    def _on_slam_odom(self, odom: Odometry) -> None:
        if self._stop.is_set():
            return
        with self._lock:
            self._store_pose_locked(self._optical_pose(pose_from_odom(odom)))
        self._work.set()

    def _store_pose_locked(self, optical: PoseStamped) -> None:
        if self._latest_pose is not None:
            latest_ts = float(self._latest_pose.ts)
            new_ts = float(optical.ts)
            skew = latest_ts - new_ts
            if skew > _POSE_DUP_TS_S and skew <= _POSE_RESET_S:
                pending = self._rollback_pose
                if pending is None:
                    # Could be a delayed copy or the first sample of a clock reset.
                    self._rollback_pose = optical
                    return
                pending_ts = float(pending.ts)
                # A second copy of the held sample has the same timestamp.
                # Confirm a reset only when the next sample advances on that clock.
                continues_reset = new_ts > pending_ts + _POSE_DUP_TS_S and abs(
                    new_ts - pending_ts
                ) < abs(new_ts - latest_ts)
                self._rollback_pose = None
                if continues_reset:
                    self._accept_pose_locked(pending)
                    self._accept_pose_locked(optical)
                    return
                # The old clock continued, so the held sample was delayed.
                if new_ts + _POSE_DUP_TS_S < latest_ts:
                    self._rollback_pose = optical
                    return
            elif self._rollback_pose is not None:
                self._rollback_pose = None
        self._accept_pose_locked(optical)

    def _accept_pose_locked(self, optical: PoseStamped) -> None:
        self._latest_pose = optical
        self._poses.append((time.monotonic(), optical))
        self._drop_stale_locked()

    def _on_depth(self, depth: Image) -> None:
        if self._stop.is_set():
            return
        with self._lock:
            self._depths.append((time.monotonic(), depth))
            self._drop_stale_locked()
        self._work.set()

    def _on_projection_pose(self, pose: PoseStamped) -> None:
        if self._stop.is_set():
            return
        optical = self._optical_pose(pose)
        with self._lock:
            self._projection_poses.append((time.monotonic(), optical))
            self._drop_stale_locked()
        self._work.set()

    def _on_color_camera_info(self, info: CameraInfo) -> None:
        if self._stop.is_set():
            return
        with self._lock:
            self._color_infos.append((time.monotonic(), info))
            self._latest_color_k = intrinsic_from_camera_info(info)
            self._drop_stale_locked()
        self._work.set()

    def _on_depth_camera_info(self, info: CameraInfo) -> None:
        if self._stop.is_set():
            return
        with self._lock:
            self._depth_infos.append((time.monotonic(), info))
            self._latest_depth_k = intrinsic_from_camera_info(info)
            self._drop_stale_locked()
        self._work.set()

    def _ingest_loop(self) -> None:
        try:
            while not self._stop.is_set():
                self._work.wait(timeout=0.1)
                self._work.clear()
                try:
                    self.process_pending()
                except Exception:
                    logger.exception("graph ingest iteration failed")
        finally:
            if not self._stop.is_set():
                self._ready.clear()

    def _pop_ready_observation(self) -> GraphObservation | None:
        with self._lock:
            if not self._colors:
                return None
            color_recv, color, bound_pose = self._colors[0]
            pose = _match_pose(self._poses, color_recv, bound_pose, self._latest_pose)
            projected = _match_exact(self._projection_poses, float(color.ts))
            depth = _match_exact(self._depths, float(color.ts))
            dropped_unpaired_depth = False
            later_projection = False
            if depth is not None and projected is None:
                later_projection = any(
                    float(item[1].ts) > float(color.ts) + _DEPTH_TS_TOL_S
                    for item in self._projection_poses
                )
                waited_projection = (time.monotonic() - color_recv) >= _DEPTH_WAIT_S
                if not later_projection and not waited_projection:
                    return None
            if projected is not None:
                pose = projected
            if pose is None:
                later_ready = self._later_color_ready_locked()
                # Pose pairing accepts a sample up to _POSE_RECV_TOL_S after the
                # image. The shorter depth wait would drop a startup frame that
                # a pose at 750 ms can still bind.
                waited_for_pose = (time.monotonic() - color_recv) >= _POSE_RECV_TOL_S
                # A later projection timestamp alone does not prove the later
                # color arrived. Keep this image until its pose wait ends.
                if later_ready or waited_for_pose:
                    # This head frame cannot bind, and a later frame can.
                    # Drop it so process_pending can advance with no more traffic.
                    self._colors.popleft()
                    if depth is not None:
                        _pop_exact(self._depths, float(color.ts))
                return None
            if depth is not None and projected is None:
                # Depth without its projection pose cannot be lifted safely.
                # Keep the color frame and drop only the unmatched depth.
                _pop_exact(self._depths, float(color.ts))
                depth = None
                dropped_unpaired_depth = True
            if depth is None and not dropped_unpaired_depth:
                _drop_older(self._depths, float(color.ts) - _DEPTH_TS_TOL_S)
                later_depth = any(
                    float(item[1].ts) > float(color.ts) + _DEPTH_TS_TOL_S for item in self._depths
                )
                waited = (time.monotonic() - color_recv) >= _DEPTH_WAIT_S
                if not later_depth and not waited:
                    return None
            self._colors.popleft()
            if projected is not None:
                _pop_exact(self._projection_poses, float(color.ts))
            else:
                _pop_pose(self._poses, pose)
                _drop_older_poses(self._poses, float(pose.ts))
            if depth is not None:
                _pop_exact(self._depths, float(color.ts))
            color_info = _pop_match(self._color_infos, float(color.ts))
            depth_info = _pop_match(self._depth_infos, float(color.ts))
            frame_id = self._frame_id
            self._frame_id += 1
        color_k = (
            intrinsic_from_camera_info(color_info)
            if color_info is not None
            else self._latest_color_k
        )
        depth_k = (
            intrinsic_from_camera_info(depth_info)
            if depth_info is not None
            else self._latest_depth_k
        )
        return GraphObservation(
            frame_id=frame_id,
            t=float(color.ts),
            color=color,
            pose=pose,
            sparse_depth=depth,
            color_intrinsic=color_k,
            depth_intrinsic=depth_k,
        )

    def _log_if_idle(self) -> None:
        """Surface empty streams without auto-falling back to a demo episode."""
        deadline = time.monotonic() + max(self.config.live_wait_s, 0.0)
        while time.monotonic() < deadline and not self._stop.is_set():
            if self._saw_live.wait(timeout=0.05):
                return
        if self._saw_live.is_set() or self._stop.is_set() or self._index.has_frames():
            return
        logger.info(
            "graph streams empty after %.1fs; index stays empty",
            self.config.live_wait_s,
        )

    def _memory_scope(self) -> str | None:
        explicit = (self.config.memory_scope or "").strip()
        return explicit or None

    def _next_live_frame_id(self) -> int:
        """Skip ids already used by the index or by leftover JPEG files."""
        next_id = self._index.next_frame_id()
        leftover_ids = jpeg_frame_ids(self._memory_dir)
        if leftover_ids:
            next_id = max(next_id, max(leftover_ids) + 1)
        return next_id

    def _optical_pose(self, pose: PoseStamped) -> PoseStamped:
        if self.config.pose_is_optical:
            return pose
        return compose_pose(pose, self._camera_mount_matrix())

    def _camera_mount_matrix(self) -> Any:
        port = getattr(self, "tf", None)
        if port is not None and getattr(port, "_transport", None) is not None:
            try:
                found = self.tfbuffer.get(
                    self.config.camera_base_frame,
                    self.config.camera_optical_frame,
                    warn=False,
                )
            except Exception:
                found = None
            if found is not None:
                return found.to_matrix()
        return self._camera_mount

    def _labels(self) -> GraphSegmenter | None:
        if not self.config.segment:
            return None
        backend = (self.config.segmenter_backend or "").strip().lower()
        if backend in _SEGMENTER_OFF:
            return None
        if not self._segmenter_ready:
            self._segmenter = load_segmenter(self.config.segmenter_backend)
            self._segmenter_ready = True
            if self._segmenter is None:
                logger.warning(
                    "live graph index will store keyframes without object names: "
                    "segmenter_backend=%r unavailable; RGB/pose/sparse_depth do not label objects",
                    self.config.segmenter_backend,
                )
        return self._segmenter

    def _persist(self, *, force: bool = False) -> Path | None:
        if not self.config.persist or self._restore_failed:
            return None
        if self._persist_closed and not force:
            return None
        return save_memory(self._index, self._memory_dir)

    def _drop_stale_locked(self) -> None:
        now = time.monotonic()
        _drop_stale_buf(self._colors, now)
        _drop_stale_buf(self._poses, now)
        _drop_stale_buf(self._depths, now)
        _drop_stale_buf(self._projection_poses, now)
        _drop_stale_buf(self._color_infos, now)
        _drop_stale_buf(self._depth_infos, now)

    def _enrich_watchdog(self) -> None:
        """Fill rooms, captions, and relations on a bounded cadence while frames arrive."""
        while not self._stop.is_set():
            time.sleep(0.5)
            try:
                self._enrich_if_idle()
            except Exception:
                logger.exception("graph enrich watchdog iteration failed")

    def _enrich_if_idle(self) -> None:
        if not self._index.has_frames():
            return
        if self._last_ingest_mono <= 0.0:
            return
        if (
            self._last_enrich_mono > 0.0
            and (time.monotonic() - self._last_enrich_mono) < _ENRICH_INTERVAL_S
        ):
            return
        if self._index.needs_enrichment(
            captions=self.config.enrich_captions,
            rooms=self._rooms_enabled(),
        ):
            self.enrich_memory()
        else:
            self._enriched = True

    def _trim_victim_pending(self, *, shutdown: bool) -> bool:
        """True when a newer live frame is about to evict the oldest retained frame."""
        if shutdown or self._stop.is_set():
            return False
        if self._index.max_frames() <= 0 or self._index.frame_count() < self._index.max_frames():
            return False
        if self._last_ingest_mono <= 0.0:
            return False
        return (time.monotonic() - self._last_ingest_mono) < _ENRICH_INTERVAL_S

    def _later_color_ready_locked(self) -> bool:
        for _recv, color, _bound in list(self._colors)[1:]:
            if _match_exact(self._projection_poses, float(color.ts)) is not None:
                return True
        return False

    def _rooms_enabled(self) -> bool:
        backend = (self.config.enrich_rooms_backend or "stream").strip().lower()
        return backend != "skip"

    def _shutdown_stopped(self, deadline: float) -> Callable[[], bool]:
        def _stopped() -> bool:
            return time.monotonic() >= deadline

        return _stopped

    def _shutdown_caption(self, deadline: float) -> CaptionFn:
        def _caption(frame_id: int, timestamp: float, jpeg_b64: str) -> tuple[str, str]:
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                raise TimeoutError("graph caption shutdown deadline")
            return caption_keyframe(
                frame_id,
                timestamp,
                jpeg_b64,
                timeout=remaining,
                max_retries=0,
            )

        return _caption


def json_dumps(value: Any) -> str:
    return json.dumps(value)


def _sample_msg(item: Any) -> Any:
    if isinstance(item, tuple):
        return item[1]
    return item


def _sample_recv(item: Any) -> float:
    if isinstance(item, tuple):
        return float(item[0])
    return 0.0


def _match_pose(
    buf: deque[tuple[float, PoseStamped]],
    color_recv: float,
    bound_pose: PoseStamped | None,
    latest_pose: PoseStamped | None = None,
) -> PoseStamped | None:
    if bound_pose is not None:
        for _recv, pose in buf:
            if pose is bound_pose:
                return pose
        # The bound sample was already consumed. Hold it instead of replaying
        # an older pose that is still sitting in the buffer.
        return bound_pose
    best: PoseStamped | None = None
    best_dt = _POSE_RECV_TOL_S
    for recv, pose in buf:
        dt = abs(float(recv) - float(color_recv))
        if dt <= best_dt:
            best_dt = dt
            best = pose
    if best is not None:
        return best
    return latest_pose


def _pop_pose(buf: deque[tuple[float, PoseStamped]], pose: PoseStamped) -> None:
    chosen_ts: float | None = None
    for index, (_recv, item) in enumerate(buf):
        if item is pose:
            chosen_ts = float(item.ts)
            del buf[index]
            break
    if chosen_ts is None:
        return
    keep: deque[tuple[float, PoseStamped]] = deque(maxlen=buf.maxlen)
    for recv, item in buf:
        if abs(float(item.ts) - chosen_ts) <= _POSE_DUP_TS_S:
            continue
        keep.append((recv, item))
    buf.clear()
    buf.extend(keep)


def _drop_older_poses(buf: deque[tuple[float, PoseStamped]], chosen_ts: float) -> None:
    """Discard poses older than the sample just paired so a stall cannot replay them."""
    keep: deque[tuple[float, PoseStamped]] = deque(maxlen=buf.maxlen)
    for recv, item in buf:
        if float(item.ts) + _POSE_DUP_TS_S < chosen_ts:
            continue
        keep.append((recv, item))
    buf.clear()
    buf.extend(keep)


def _match_exact(buf: deque[tuple[float, Any]], ts: float) -> Any | None:
    for item in buf:
        msg = _sample_msg(item)
        if abs(float(getattr(msg, "ts", 0.0)) - ts) <= _DEPTH_TS_TOL_S:
            return msg
    return None


def _drop_older(buf: deque[tuple[float, Any]], cutoff: float) -> None:
    while buf and float(getattr(_sample_msg(buf[0]), "ts", 0.0)) < cutoff:
        buf.popleft()


def _drop_stale_buf(buf: deque[Any], now: float) -> None:
    if not buf:
        return
    newest_ts = float(getattr(_sample_msg(buf[-1]), "ts", 0.0))
    cutoff_ts = newest_ts - _BUFFER_MAX_AGE_S
    cutoff_recv = now - _BUFFER_MAX_AGE_S
    while buf and (
        float(getattr(_sample_msg(buf[0]), "ts", 0.0)) < cutoff_ts
        or _sample_recv(buf[0]) < cutoff_recv
    ):
        buf.popleft()


def _pop_match(buf: deque[tuple[float, Any]], ts: float) -> Any | None:
    best_i: int | None = None
    best_dt = _PAIR_TOL_S
    for index, item in enumerate(buf):
        dt = abs(float(getattr(_sample_msg(item), "ts", 0.0)) - ts)
        if dt <= best_dt:
            best_dt = dt
            best_i = index
    if best_i is None:
        return None
    item = buf[best_i]
    del buf[best_i]
    return _sample_msg(item)


def _pop_exact(buf: deque[tuple[float, Any]], ts: float) -> Any | None:
    for index, item in enumerate(buf):
        msg = _sample_msg(item)
        if abs(float(getattr(msg, "ts", 0.0)) - ts) <= _DEPTH_TS_TOL_S:
            del buf[index]
            return msg
    return None
