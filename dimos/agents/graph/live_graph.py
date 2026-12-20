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

import threading
import time
from typing import Any

from reactivex.disposable import Disposable

from dimos.agents.graph.index import GraphIndex
from dimos.agents.graph.observation import GraphObservation, pose_from_odom, sparsify_depth
from dimos.agents.graph.replay_feed import iter_replay_observations
from dimos.agents.graph.segment import GraphSegmenter, complete_detections, load_default_segmenter
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Image import Image
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


class LiveGraphBuilderConfig(ModuleConfig):
    fallback_episode: str | None = None
    fallback_stride: int = 10
    sparse_stride: int = 8
    live_wait_s: float = 2.0
    keyframe_min_dt: float = 0.0
    max_frames: int = 400
    max_replay_frames: int = 0
    segment: bool = True
    use_artifact_centers: bool = False


class LiveGraphBuilder(Module):
    """Subscribe to color, pose, and compact depth, then keep a retrieval index.

    Raw lidar is not an input. Compact geometry is a sparse depth ``Image``.
    RGB plus that depth cannot name objects, so an offboard OneFormer pass
    labels each keyframe. Prebuilt artifact centers are used only when
    ``use_artifact_centers`` is set. When the live streams stay empty,
    ``fallback_episode`` replays the same three streams.
    """

    config: LiveGraphBuilderConfig

    color_image: In[Image]
    odom: In[PoseStamped]
    slam_odom: In[Odometry]
    sparse_depth: In[Image]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._index = GraphIndex(
            max_frames=self.config.max_frames,
            source={"kind": "m20-graph-agent", "mode": "live"},
        )
        self._lock = threading.Lock()
        self._latest_color: Image | None = None
        self._latest_pose: PoseStamped | None = None
        self._latest_depth: Image | None = None
        self._frame_id = 0
        self._last_keyframe_t = 0.0
        self._saw_live = threading.Event()
        self._stop = threading.Event()
        self._fallback_thread: threading.Thread | None = None
        self._segmenter: GraphSegmenter | None = None
        self._segmenter_ready = False

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(Disposable(self.color_image.subscribe(self._on_color)))
        self.register_disposable(Disposable(self.odom.subscribe(self._on_odom)))
        self.register_disposable(Disposable(self.slam_odom.subscribe(self._on_slam_odom)))
        self.register_disposable(Disposable(self.sparse_depth.subscribe(self._on_depth)))
        if self.config.fallback_episode:
            self._fallback_thread = threading.Thread(
                target=self._fallback_if_idle,
                name="graph-replay-fallback",
                daemon=True,
            )
            self._fallback_thread.start()

    @rpc
    def stop(self) -> None:
        self._stop.set()
        thread = self._fallback_thread
        if thread is not None:
            thread.join(timeout=2.0)
        super().stop()

    @rpc
    def index_snapshot(self) -> str:
        """Current retrieval_index.v1 JSON."""
        return self._index.snapshot_json()

    @rpc
    def frame_jpeg_b64(self, frame_id: int) -> str:
        """Stored RGB JPEG for one keyframe, or empty when the frame has no pixels."""
        return self._index.frame_jpeg_b64(frame_id)

    def ingest_observation(self, observation: GraphObservation) -> None:
        """Shared live/replay entry. Replay and stream callbacks both land here."""
        if observation.sparse_depth is not None and self.config.sparse_stride > 1:
            observation.sparse_depth = sparsify_depth(
                observation.sparse_depth, self.config.sparse_stride
            )
        observation.detections = complete_detections(
            observation.color,
            observation.detections,
            self._labels(),
        )
        self._index.ingest_observation(observation)

    def set_segmenter(self, segmenter: GraphSegmenter | None) -> None:
        """Inject an offboard labeler. Tests use this instead of loading OneFormer."""
        self._segmenter = segmenter
        self._segmenter_ready = True

    def replay_episode(self, episode: str) -> int:
        """Feed recorded frames through ``ingest_observation``. Returns frame count."""
        self._index.set_source({"kind": "m20-graph-agent", "mode": "replay", "episode": episode})
        count = 0
        for observation in iter_replay_observations(
            episode=episode,
            stride=self.config.fallback_stride,
            sparse_stride=1,
            max_frames=self.config.max_replay_frames,
            use_artifact_centers=self.config.use_artifact_centers,
        ):
            if self._stop.is_set():
                break
            self.ingest_observation(observation)
            count += 1
        return count

    def _on_color(self, image: Image) -> None:
        with self._lock:
            self._latest_color = image
        self._saw_live.set()
        self._maybe_keyframe(image.ts)

    def _on_odom(self, pose: PoseStamped) -> None:
        with self._lock:
            self._latest_pose = pose

    def _on_slam_odom(self, odom: Odometry) -> None:
        with self._lock:
            self._latest_pose = pose_from_odom(odom)

    def _on_depth(self, depth: Image) -> None:
        with self._lock:
            self._latest_depth = depth

    def _maybe_keyframe(self, ts: float) -> None:
        min_dt = self.config.keyframe_min_dt
        if min_dt > 0 and self._last_keyframe_t and (ts - self._last_keyframe_t) < min_dt:
            return
        with self._lock:
            color = self._latest_color
            pose = self._latest_pose
            depth = self._latest_depth
            frame_id = self._frame_id
            self._frame_id += 1
        if color is None:
            return
        self._last_keyframe_t = ts
        self.ingest_observation(
            GraphObservation(
                frame_id=frame_id,
                t=float(ts),
                color=color,
                pose=pose,
                sparse_depth=depth,
            )
        )

    def _fallback_if_idle(self) -> None:
        deadline = time.monotonic() + max(self.config.live_wait_s, 0.0)
        while time.monotonic() < deadline and not self._stop.is_set():
            if self._saw_live.wait(timeout=0.05):
                return
        if self._saw_live.is_set() or self._stop.is_set():
            return
        episode = self.config.fallback_episode
        if not episode:
            return
        logger.info("no live graph streams; replaying episode %s", episode)
        try:
            self.replay_episode(episode)
        except FileNotFoundError:
            logger.exception("graph replay fallback failed for %s", episode)

    def _labels(self) -> GraphSegmenter | None:
        if not self.config.segment:
            return None
        if not self._segmenter_ready:
            self._segmenter = load_default_segmenter()
            self._segmenter_ready = True
            if self._segmenter is None:
                logger.warning(
                    "live graph index will store keyframes without object names: "
                    "RGB, pose, and sparse depth do not label objects"
                )
        return self._segmenter
