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

"""Publish replayed Image, pose, and compact depth on the live graph topics."""

from __future__ import annotations

import threading
import time
from typing import Any

from dimos.agents.graph.observation import GraphObservation, camera_info_from_intrinsic
from dimos.agents.graph.replay_feed import iter_replay_observations
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import Out
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


class GraphReplaySourceConfig(ModuleConfig):
    # Required for replay; set via config / CLI (no hardcoded demo episode).
    episode: str | None = None
    stride: int = 10
    sparse_stride: int = 8
    max_frames: int = 0
    publish_hz: float = 10.0
    use_artifact_centers: bool = False


class GraphReplaySource(Module):
    """Replay publisher for ``color_image``, ``odom``, and ``sparse_depth``."""

    config: GraphReplaySourceConfig

    color_image: Out[Image]
    odom: Out[PoseStamped]
    sparse_depth: Out[Image]
    color_camera_info: Out[CameraInfo]
    depth_camera_info: Out[CameraInfo]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    @rpc
    def start(self) -> None:
        super().start()
        if not self.config.episode:
            logger.error(
                "graph replay source missing episode; set GraphReplaySource.episode via config/CLI"
            )
            return
        self._thread = threading.Thread(target=self._publish_loop, name="graph-replay", daemon=True)
        self._thread.start()

    @rpc
    def stop(self) -> None:
        self._stop.set()
        thread = self._thread
        if thread is not None:
            thread.join(timeout=2.0)
        super().stop()

    def _publish_loop(self) -> None:
        period = 1.0 / self.config.publish_hz if self.config.publish_hz > 0 else 0.0
        episode = self.config.episode
        if not episode:
            return
        try:
            observations = iter_replay_observations(
                episode=episode,
                stride=self.config.stride,
                sparse_stride=self.config.sparse_stride,
                max_frames=self.config.max_frames,
                use_artifact_centers=self.config.use_artifact_centers,
            )
            for observation in observations:
                if self._stop.is_set():
                    return
                if observation.pose is not None:
                    self.odom.publish(observation.pose)
                if observation.sparse_depth is not None:
                    self.sparse_depth.publish(observation.sparse_depth)
                if observation.color is not None:
                    self._publish_camera_info(observation)
                    self.color_image.publish(observation.color)
                if period:
                    time.sleep(period)
        except FileNotFoundError:
            logger.exception("graph replay source has no scene or artifacts for %s", episode)
        except ValueError:
            logger.exception("graph replay source misconfigured")

    def _publish_camera_info(self, observation: GraphObservation) -> None:
        color = observation.color
        depth = observation.sparse_depth
        color_k = observation.color_intrinsic
        depth_k = observation.depth_intrinsic
        ts = float(observation.t)
        if color is not None and color_k is not None:
            height, width = color.data.shape[:2]
            self.color_camera_info.publish(
                camera_info_from_intrinsic(
                    color_k, width=int(width), height=int(height), ts=ts, frame_id="color"
                )
            )
        if depth is not None and depth_k is not None:
            height, width = depth.data.shape[:2]
            self.depth_camera_info.publish(
                camera_info_from_intrinsic(
                    depth_k, width=int(width), height=int(height), ts=ts, frame_id="depth"
                )
            )
