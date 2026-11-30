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

"""Streaming LingBot camera clouds placed by measured, capture-time transforms."""

from __future__ import annotations

import asyncio
from collections import deque
from collections.abc import AsyncIterator
from pathlib import Path
import shutil
import sys
import time
from typing import Any

import numpy as np
from pydantic import Field, model_validator

from dimos.constants import CACHE_DIR
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.CompressedImage import CompressedImage
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.perception.lingbot.client import LingBotClient
from dimos.perception.lingbot.geometry import (
    CameraRectifier,
    DepthGeometryConfig,
    FloatArray,
    FrameGeometry,
    MetricDepth,
    transform_points,
)
from dimos.protocol.tf.tf import TF
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


class LingBotDepthConfig(DepthGeometryConfig, ModuleConfig):
    checkpoint: str = str(CACHE_DIR / "lingbot-map-v2" / "model_weights.pt")
    # Empty selects config.json next to the checkpoint.
    model_config_path: str = ""
    worker_python: str = sys.executable
    source_dir: str | None = None
    cuda_home: str | None = None
    worker_timeout_s: float = Field(default=120.0, gt=0.0)
    max_frames: int = Field(default=256, ge=24, le=1024)
    max_hz: float = Field(default=5.0, gt=0.0)
    reset_gap_s: float = Field(default=5.0, gt=0.0)
    world_frame: str = "odom"
    height_frame: str = "base_link"
    lidar_frame: str = "lidar_pointlio_link"
    tf_tolerance_s: float = Field(default=0.2, ge=0.0)
    max_lidar_age_s: float = Field(default=0.25, gt=0.0)
    # Zero is for historical, unpaced replay only. Live clouds keep original stamps.
    max_output_age_s: float = Field(default=1.0, ge=0.0)
    rectified_width: int = Field(default=480, ge=32)
    rectified_height: int = Field(default=384, ge=32)

    @model_validator(mode="after")
    def capacity_exceeds_calibration(self) -> LingBotDepthConfig:
        if self.max_frames <= self.calibration_frames:
            raise ValueError("max_frames must leave room after scale calibration")
        return self

    def model_paths(self) -> tuple[Path, Path]:
        checkpoint = Path(self.checkpoint).expanduser().resolve()
        config = (
            Path(self.model_config_path).expanduser().resolve()
            if self.model_config_path
            else checkpoint.with_name("config.json")
        )
        return checkpoint, config


class LingBotDepth(Module):
    """Image -> inferred camera-frame cloud; LiDAR is used only for startup scale.

    All handlers and status RPCs run on the module loop. The async image
    dispatcher keeps only the latest unprocessed image. The model runs in its
    own interpreter; no Torch dependency is imported into the DimOS worker.
    """

    config: LingBotDepthConfig
    dedicated_worker = True

    image: In[CompressedImage]
    camera_info: In[CameraInfo]
    lidar_reference: In[PointCloud2]
    tf: In[TFMessage]
    depth_cloud: Out[PointCloud2]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._client: LingBotClient | None = None
        self._rectifier: CameraRectifier | None = None
        self._camera_key: tuple[Any, ...] | None = None
        self._camera_frame = ""
        self._geometry = MetricDepth(self.config)
        self._lidar: deque[tuple[float, FloatArray]] = deque(maxlen=32)
        self._pending: dict[int, FrameGeometry] = {}
        self._lock = asyncio.Lock()
        self._stopping = asyncio.Event()
        self._epoch = 0
        self._next_id = 0
        self._epoch_frames = 0
        self._last_stamp: float | None = None
        self._stage = "not started"
        self._published = 0
        self._dropped_stale = 0
        self._rejected_reference = 0
        self._last_cloud_stamp: float | None = None

    @classmethod
    def check_dependencies(cls, **kwargs: Any) -> None:
        config = LingBotDepthConfig(**kwargs)
        for path in config.model_paths():
            if not path.is_file():
                raise FileNotFoundError(
                    f"LingBot file missing: {path}; set --lingbotdepth.checkpoint and install the paired config.json"
                )
        if shutil.which(config.worker_python) is None:
            raise FileNotFoundError(f"LingBot interpreter missing: {config.worker_python}")

    def _create_tfbuffer(self, port: Any) -> TF:
        return TF(port, buffer_size=max(10.0, self.config.reset_gap_s + 2.0))

    async def main(self) -> AsyncIterator[None]:
        self.check_dependencies(**self.config.model_dump())
        self._stopping.clear()
        # Subscribe before cameras arrive; transforms cannot be recovered later.
        _ = self.tfbuffer
        checkpoint, model_config = self.config.model_paths()
        self._client = LingBotClient(
            self.config.worker_python,
            checkpoint,
            model_config,
            self.config.max_frames,
            self.config.source_dir,
            self.config.cuda_home,
            self.config.worker_timeout_s,
        )
        try:
            self._stage = "loading model"
            await self._client.start()
            self._stage = "waiting for calibrated camera and LiDAR"
            yield
        finally:
            self._stopping.set()
            await self._client.close()
            self._client = None
            self._stage = "stopped"

    async def handle_camera_info(self, info: CameraInfo) -> None:
        if info.width <= 0 or info.height <= 0 or len(info.K) != 9 or not info.frame_id:
            logger.warning("Ignoring invalid LingBot CameraInfo")
            return
        if info.distortion_model not in ("", "plumb_bob", "rational_polynomial"):
            raise ValueError(f"Unsupported camera distortion model: {info.distortion_model}")
        key = (info.frame_id, info.width, info.height, tuple(info.K), tuple(info.D))
        if key == self._camera_key:
            return
        async with self._lock:
            if self._camera_key is not None:
                await self._reset("camera calibration changed")
            self._rectifier = CameraRectifier(
                np.asarray(info.K, dtype=np.float64).reshape(3, 3),
                np.asarray(info.D, dtype=np.float64),
                (info.width, info.height),
                (self.config.rectified_width, self.config.rectified_height),
            )
            self._camera_key, self._camera_frame = key, info.frame_id

    async def handle_lidar_reference(self, cloud: PointCloud2) -> None:
        # Positive frame allowlist also protects against accidental topic feedback.
        if cloud.frame_id != self.config.lidar_frame or not np.isfinite(cloud.ts):
            self._rejected_reference += 1
            return
        pose = self.tfbuffer.get(
            self.config.world_frame,
            cloud.frame_id,
            cloud.ts,
            self.config.tf_tolerance_s,
            warn=False,
        )
        if pose is None:
            return
        points = np.asarray(cloud.points_f32(), dtype=np.float64)
        self._lidar.append((cloud.ts, transform_points(points, pose.to_matrix())))

    async def _reset(self, reason: str) -> None:
        if self._client is None:
            raise RuntimeError("LingBot is not running")
        try:
            await self._client.reset()
        except (
            RuntimeError,
            ValueError,
            OSError,
            EOFError,
            asyncio.IncompleteReadError,
            TimeoutError,
        ):
            self._stage = "worker failed"
            raise
        self._geometry = MetricDepth(self.config)
        self._pending.clear()
        self._epoch += 1
        self._epoch_frames = 0
        self._last_stamp = None
        self._stage = "calibrating scale"
        logger.info("LingBot stream restarted", reason=reason, epoch=self._epoch)

    async def handle_image(self, image: CompressedImage) -> None:
        if self._stopping.is_set() or self._client is None or self._stage == "worker failed":
            return
        async with self._lock:
            await self._process_image(image)

    async def _process_image(self, image: CompressedImage) -> None:
        if (
            self._rectifier is None
            or image.frame_id != self._camera_frame
            or not np.isfinite(image.ts)
        ):
            return
        if self._last_stamp is not None:
            dt = image.ts - self._last_stamp
            if dt < 0 or dt > self.config.reset_gap_s:
                if dt < 0:
                    self._lidar.clear()
                await self._reset("capture clock jump or camera gap")
            elif dt < 1 / self.config.max_hz - 1e-6:
                return
        if self._epoch_frames >= self.config.max_frames:
            await self._reset("stream capacity")
        camera = self.tfbuffer.get(
            self.config.world_frame,
            image.frame_id,
            image.ts,
            self.config.tf_tolerance_s,
            warn=False,
        )
        height = self.tfbuffer.get(
            self.config.height_frame,
            image.frame_id,
            image.ts,
            self.config.tf_tolerance_s,
            warn=False,
        )
        if camera is None or height is None:
            self._stage = "waiting for capture-time TF"
            return
        candidates = [
            (ts, points)
            for ts, points in self._lidar
            if 0 <= image.ts - ts <= self.config.max_lidar_age_s
        ]
        anchors = np.empty((0, 3), dtype=np.float64)
        if candidates:
            _, points = max(candidates, key=lambda pair: pair[0])
            anchors = transform_points(points, np.linalg.inv(camera.to_matrix()))
        elif self._geometry.scale is None:
            self._stage = "waiting for measured LiDAR"
            return
        rgb = self._rectifier.decode(image.data)
        input_id = self._next_id
        self._next_id += 1
        self._epoch_frames += 1
        self._last_stamp = image.ts
        self._pending[input_id] = FrameGeometry(
            image.ts,
            image.frame_id,
            self._rectifier.intrinsics,
            self._rectifier.output_size,
            height.to_matrix(),
            anchors,
        )
        assert self._client is not None
        try:
            output = await self._client.predict(rgb, input_id)
        except (
            RuntimeError,
            ValueError,
            OSError,
            EOFError,
            asyncio.IncompleteReadError,
            TimeoutError,
        ):
            self._stage = "worker failed"
            raise
        ids = output["input_ids"].tolist()
        for index, result_id in enumerate(ids):
            frame = self._pending.pop(result_id)
            cloud = self._geometry.cloud(output["depth"][index], output["confidence"][index], frame)
            if cloud is None:
                continue
            if (
                self.config.max_output_age_s
                and time.time() - frame.stamp > self.config.max_output_age_s
            ):
                self._dropped_stale += 1
                continue
            cloud_points, confidence = cloud
            if len(cloud_points):
                self.depth_cloud.publish(
                    PointCloud2.from_numpy(
                        cloud_points,
                        frame_id=frame.frame_id,
                        timestamp=frame.stamp,
                        intensities=confidence,
                    )
                )
                self._published += 1
                self._last_cloud_stamp = frame.stamp
        self._stage = "mapping" if self._geometry.scale is not None else "calibrating scale"

    @rpc
    async def status(self) -> dict[str, Any]:
        return {
            "stage": self._stage,
            "epoch": self._epoch,
            "epoch_frames": self._epoch_frames,
            "scale": self._geometry.scale,
            "scale_spread": self._geometry.spread,
            "calibration_frames": self._geometry.calibrated_frames,
            "published_clouds": self._published,
            "last_cloud_stamp": self._last_cloud_stamp,
            "dropped_stale": self._dropped_stale,
            "rejected_reference": self._rejected_reference,
        }
