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
import json
from pathlib import Path
import threading
import time
from typing import Any

import numpy as np
from numpy.typing import NDArray
from reactivex.disposable import Disposable

from dimos.agents.graph.enrich import enrich_index
from dimos.agents.graph.index import GraphIndex
from dimos.agents.graph.memory_store import load_memory, resolve_memory_dir, save_memory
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
_BUFFER_LIMIT = 400
_ENRICH_STABLE_S = 3.0


class LiveGraphBuilderConfig(ModuleConfig):
    fallback_episode: str | None = None
    fallback_stride: int = 10
    sparse_stride: int = 8
    live_wait_s: float = 2.0
    keyframe_min_dt: float = 0.0
    max_frames: int = 400
    max_replay_frames: int = 0
    segment: bool = True
    # Pluggable backend name: "oneformer" (default), "none", or a registered id.
    segmenter_backend: str = DEFAULT_SEGMENTER_BACKEND
    use_artifact_centers: bool = False
    persist: bool = True
    memory_dir: str | None = None
    # Episode/run key for the default memory bank when memory_dir is unset.
    memory_scope: str | None = None
    enrich: bool = True
    enrich_captions: bool = True
    # Live rooms use the stream-agnostic writer. Set "scannet" only for optional
    # ScanNet replay room enrich (requires enrich_episode + tar).
    enrich_rooms_backend: str = "stream"
    enrich_episode: str | None = None
    # Live M20 pose is the body. Replay ScanNet pose is already the depth camera.
    pose_is_optical: bool = True
    replay_memory: bool = False
    camera_xyz: tuple[float, float, float] = (0.37646, 0.0, 0.03738)
    camera_base_frame: str = "base_link"
    camera_optical_frame: str = "front_camera_optical"


class LiveGraphBuilder(Module):
    """Subscribe to color, pose, and compact depth, then keep a retrieval index.

    Raw lidar is not an input. Compact geometry is a sparse depth ``Image``.
    RGB plus that depth cannot name objects, so a configurable offboard
    segmenter (default OneFormer) labels each keyframe. Prebuilt artifact
    centers are used only when ``use_artifact_centers`` is set. Optional
    ScanNet replay runs only when ``fallback_episode`` is set explicitly.
    Live room enrich never opens a ScanNet tar / SceneSync.
    """

    config: LiveGraphBuilderConfig

    color_image: In[Image]
    odom: In[PoseStamped]
    slam_odom: In[Odometry]
    sparse_depth: In[Image]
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
        self._colors: deque[Image] = deque(maxlen=_BUFFER_LIMIT)
        self._poses: deque[PoseStamped] = deque(maxlen=_BUFFER_LIMIT)
        self._depths: deque[Image] = deque(maxlen=_BUFFER_LIMIT)
        self._color_infos: deque[CameraInfo] = deque(maxlen=_BUFFER_LIMIT)
        self._depth_infos: deque[CameraInfo] = deque(maxlen=_BUFFER_LIMIT)
        self._latest_color_k: NDArray[np.float64] | None = None
        self._latest_depth_k: NDArray[np.float64] | None = None
        self._frame_id = 0
        self._last_keyframe_t = 0.0
        self._saw_live = threading.Event()
        self._stop = threading.Event()
        self._work = threading.Event()
        self._fallback_thread: threading.Thread | None = None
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

    @rpc
    def start(self) -> None:
        super().start()
        self.restore_memory()
        if self.config.segment and self._segmenter is None and self._labels() is None:
            raise RuntimeError(
                "graph segmenter "
                f"{self.config.segmenter_backend!r} is unavailable; install the graph extra "
                "(torch and transformers) or set segmenter_backend to none"
            )
        self.register_disposable(Disposable(self.color_image.subscribe(self._on_color)))
        self.register_disposable(Disposable(self.odom.subscribe(self._on_odom)))
        self.register_disposable(Disposable(self.slam_odom.subscribe(self._on_slam_odom)))
        self.register_disposable(Disposable(self.sparse_depth.subscribe(self._on_depth)))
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
        if self.config.fallback_episode:
            self._fallback_thread = threading.Thread(
                target=self._fallback_if_idle,
                name="graph-replay-fallback",
                daemon=True,
            )
            self._fallback_thread.start()
        else:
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
        self._ready.clear()
        self._stop.set()
        self._work.set()
        thread = self._fallback_thread
        if thread is not None:
            thread.join(timeout=30.0)
        idle = self._idle_thread
        if idle is not None:
            idle.join(timeout=2.0)
        ingest = self._ingest_thread
        if ingest is not None:
            ingest.join(timeout=30.0)
        enrich = self._enrich_thread
        if enrich is not None:
            enrich.join(timeout=30.0)
        if (
            self.config.enrich
            and self._index.has_frames()
            and not self._enriched
            and (enrich is None or not enrich.is_alive())
        ):
            self.enrich_memory()
        self._persist()
        super().stop()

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
            return False
        try:
            loaded = load_memory(self._index, self._memory_dir)
        except Exception:
            logger.exception("graph memory reload failed from %s", self._memory_dir)
            return False
        if loaded:
            self._frame_id = self._index.next_frame_id()
            logger.info("graph memory reloaded from %s", self._memory_dir)
            if self.config.enrich and self._index.needs_enrichment():
                # Fill empty fields after subscriptions are up, not during start.
                logger.info("graph memory needs enrichment after reload")
        else:
            logger.info("graph memory empty or missing at %s", self._memory_dir)
        return loaded

    def persist_memory(self) -> Path | None:
        """Write the current memory bank to disk."""
        return self._persist()

    @rpc
    def enrich_memory(self) -> str:
        """Fill rooms, captions, and relations. Live rooms stay stream-agnostic."""
        if not self.config.enrich:
            return json_dumps({"ran": False, "reason": "enrich_disabled"})
        with self._enrich_lock:
            episode = self.config.enrich_episode or self.config.fallback_episode
            rooms_backend = (self.config.enrich_rooms_backend or "stream").strip().lower()
            # Live path must never SceneSync unless explicitly opting into scannet.
            if rooms_backend not in {"stream", "scannet", "skip"}:
                rooms_backend = "stream"
            summary = enrich_index(
                self._index,
                episode=episode,
                captions=self.config.enrich_captions,
                rooms_backend=rooms_backend,  # type: ignore[arg-type]
            )
            self._last_enrich = summary
            self._enriched = True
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
        """Shared live/replay entry. Replay and stream callbacks both land here."""
        if self._index.has_time(observation.t):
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
            # Color-only keyframes can still be labeled; depth-less centers stay None.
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
        self._index.ingest_observation(observation)
        self._enriched = False
        self._persist()

    def set_segmenter(self, segmenter: GraphSegmenter | None) -> None:
        """Inject an offboard labeler. Tests use this instead of loading OneFormer."""
        self._segmenter = segmenter
        self._segmenter_ready = True

    def replay_episode(self, episode: str) -> int:
        """Feed recorded frames through ``ingest_observation``. Returns frame count."""
        from dimos.agents.graph.replay_feed import iter_replay_observations

        self._index.set_source({"kind": "m20-graph-agent", "mode": "replay", "episode": episode})
        count = 0
        try:
            observations = iter_replay_observations(
                episode=episode,
                stride=self.config.fallback_stride,
                sparse_stride=1,
                max_frames=self.config.max_replay_frames,
                use_artifact_centers=self.config.use_artifact_centers,
            )
            for observation in observations:
                if self._stop.is_set():
                    break
                self.ingest_observation(observation)
                count += 1
        except FileNotFoundError:
            logger.exception("graph replay failed for episode %s", episode)
            return count
        if count and self.config.enrich:
            if not self.config.enrich_episode:
                self.config.enrich_episode = episode
            self.enrich_memory()
        return count

    def process_pending(self) -> int:
        """Pair buffered stream samples and ingest ready keyframes."""
        if self._stop.is_set():
            return 0
        processed = 0
        while True:
            observation = self._pop_ready_observation()
            if observation is None:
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

    def _on_color(self, image: Image) -> None:
        with self._lock:
            self._colors.append(image)
        self._saw_live.set()
        self._work.set()

    def _on_odom(self, pose: PoseStamped) -> None:
        with self._lock:
            self._poses.append(self._optical_pose(pose))
        self._work.set()

    def _on_slam_odom(self, odom: Odometry) -> None:
        with self._lock:
            self._poses.append(self._optical_pose(pose_from_odom(odom)))
        self._work.set()

    def _on_depth(self, depth: Image) -> None:
        with self._lock:
            self._depths.append(depth)
        self._work.set()

    def _on_color_camera_info(self, info: CameraInfo) -> None:
        with self._lock:
            self._color_infos.append(info)
            self._latest_color_k = intrinsic_from_camera_info(info)
        self._work.set()

    def _on_depth_camera_info(self, info: CameraInfo) -> None:
        with self._lock:
            self._depth_infos.append(info)
            self._latest_depth_k = intrinsic_from_camera_info(info)
        self._work.set()

    def _ingest_loop(self) -> None:
        while not self._stop.is_set():
            self._work.wait(timeout=0.1)
            self._work.clear()
            self.process_pending()

    def _pop_ready_observation(self) -> GraphObservation | None:
        with self._lock:
            if not self._colors or not self._poses or not self._depths:
                return None
            color = self._colors[0]
            pose = _match(self._poses, float(color.ts))
            if pose is None:
                _drop_older(self._poses, float(color.ts) - _PAIR_TOL_S)
                if self._poses and float(self._poses[0].ts) > float(color.ts) + _PAIR_TOL_S:
                    self._colors.popleft()
                return None
            depth = _match(self._depths, float(pose.ts))
            if depth is None:
                _drop_older(self._depths, float(pose.ts) - _PAIR_TOL_S)
                return None
            self._colors.popleft()
            _pop_match(self._poses, float(color.ts))
            _pop_match(self._depths, float(pose.ts))
            color_info = _pop_match(self._color_infos, float(pose.ts))
            depth_info = _pop_match(self._depth_infos, float(pose.ts))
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
            t=float(pose.ts),
            color=color,
            pose=pose,
            sparse_depth=depth,
            color_intrinsic=color_k,
            depth_intrinsic=depth_k,
        )

    def _fallback_if_idle(self) -> None:
        deadline = time.monotonic() + max(self.config.live_wait_s, 0.0)
        while time.monotonic() < deadline and not self._stop.is_set():
            if self._saw_live.wait(timeout=0.05):
                return
        if self._saw_live.is_set() or self._stop.is_set():
            return
        if self._index.has_frames():
            logger.info("graph memory already loaded; skip replay fallback")
            return
        episode = self.config.fallback_episode
        if not episode:
            logger.info(
                "no live graph streams after %.1fs; fallback disabled "
                "(set fallback_episode to replay ScanNet)",
                self.config.live_wait_s,
            )
            return
        logger.info("no live graph streams; replaying episode %s", episode)
        try:
            self.replay_episode(episode)
        except FileNotFoundError:
            logger.exception("graph replay fallback failed for %s", episode)

    def _log_if_idle(self) -> None:
        """Surface empty streams without auto-falling back to a demo episode."""
        deadline = time.monotonic() + max(self.config.live_wait_s, 0.0)
        while time.monotonic() < deadline and not self._stop.is_set():
            if self._saw_live.wait(timeout=0.05):
                return
        if self._saw_live.is_set() or self._stop.is_set() or self._index.has_frames():
            return
        logger.info(
            "graph streams empty after %.1fs; index stays empty (no fallback_episode configured)",
            self.config.live_wait_s,
        )

    def _memory_scope(self) -> str | None:
        explicit = (
            self.config.memory_scope or self.config.enrich_episode or self.config.fallback_episode
        )
        if explicit:
            return explicit
        if self.config.replay_memory:
            return "replay"
        return None

    def _optical_pose(self, pose: PoseStamped) -> PoseStamped:
        if self.config.pose_is_optical:
            return pose
        return compose_pose(pose, self._camera_mount_matrix())

    def _camera_mount_matrix(self) -> Any:
        port = getattr(self, "tf", None)
        if port is not None and getattr(port, "_transport", None) is not None:
            try:
                found = self.tfbuffer.get_transform(
                    self.config.camera_base_frame,
                    self.config.camera_optical_frame,
                )
            except Exception:
                found = None
            if found is not None:
                return found.to_matrix()
        return self._camera_mount

    def _labels(self) -> GraphSegmenter | None:
        if not self.config.segment:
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

    def _persist(self) -> Path | None:
        if not self.config.persist:
            return None
        return save_memory(self._index, self._memory_dir)

    def _enrich_watchdog(self) -> None:
        """After stream ingest goes quiet, fill rooms/captions/relations once."""
        last_n = 0
        stable_since: float | None = None
        while not self._stop.is_set():
            time.sleep(0.5)
            if self._enriched or not self._index.has_frames():
                continue
            n_frames = int(self._index.snapshot().get("stats", {}).get("n_frames") or 0)
            if n_frames <= 0:
                continue
            now = time.monotonic()
            if n_frames != last_n:
                last_n = n_frames
                stable_since = now
                continue
            if stable_since is None:
                stable_since = now
                continue
            if (now - stable_since) < _ENRICH_STABLE_S:
                continue
            if self._index.needs_enrichment():
                self.enrich_memory()
            else:
                self._enriched = True


def json_dumps(value: Any) -> str:
    return json.dumps(value)


def _match(buf: deque[Any], ts: float) -> Any | None:
    best: Any | None = None
    best_dt = _PAIR_TOL_S
    for item in buf:
        dt = abs(float(getattr(item, "ts", 0.0)) - ts)
        if dt <= best_dt:
            best_dt = dt
            best = item
    return best


def _drop_older(buf: deque[Any], cutoff: float) -> None:
    while buf and float(getattr(buf[0], "ts", 0.0)) < cutoff:
        buf.popleft()


def _pop_match(buf: deque[Any], ts: float) -> Any | None:
    best_i: int | None = None
    best_dt = _PAIR_TOL_S
    for index, item in enumerate(buf):
        dt = abs(float(getattr(item, "ts", 0.0)) - ts)
        if dt <= best_dt:
            best_dt = dt
            best_i = index
    if best_i is None:
        return None
    item = buf[best_i]
    del buf[best_i]
    return item
