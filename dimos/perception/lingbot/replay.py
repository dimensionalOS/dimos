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

"""Paced RGB/LiDAR fixture playback, started explicitly after the stack is ready."""

from __future__ import annotations

import asyncio
from collections.abc import AsyncIterator
from contextlib import suppress
import json
from pathlib import Path
import time
from typing import Any

import numpy as np
from pydantic import Field

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import Out
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.CompressedImage import CompressedImage
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.tf2_msgs.TFMessage import TFMessage


class LingBotReplayConfig(ModuleConfig):
    dataset: str = ""
    # Slower playback preserves capture-time spacing, useful on smaller GPUs.
    speed: float = Field(default=1.0, gt=0.0, le=1.0)
    world_frame: str = "odom"
    base_frame: str = "base_link"
    lidar_frame: str = "lidar_pointlio_link"


class LingBotReplay(Module):
    """Replay extracted Sim2 or R1 fixtures without a robot connection.

    Fixture LiDAR must already exclude robot-body points. RGB stays raw;
    CameraInfo contains the raw camera calibration. Ground-truth depths are
    never read. See the R1 LingBot documentation for the fixture layout.
    """

    config: LingBotReplayConfig
    tf: Out[TFMessage]
    head_left_color: Out[CompressedImage]
    head_left_info: Out[CameraInfo]
    body_cleared_cloud: Out[PointCloud2]
    pointlio_base_pose: Out[PoseStamped]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._task: asyncio.Task[None] | None = None
        self._events: list[tuple[float, int, Path]] = []
        self._metadata: dict[str, Any] = {}
        self._published_images = 0
        self._published_scans = 0

    @classmethod
    def check_dependencies(cls, **kwargs: Any) -> None:
        config = LingBotReplayConfig(**kwargs)
        if (
            not config.dataset
            or not (Path(config.dataset).expanduser() / "metadata.json").is_file()
        ):
            raise FileNotFoundError(
                "Set --lingbotreplay.dataset to an extracted Sim2/R1 fixture directory"
            )

    async def main(self) -> AsyncIterator[None]:
        self.check_dependencies(**self.config.model_dump())
        root = Path(self.config.dataset).expanduser()
        self._metadata = json.loads((root / "metadata.json").read_text())
        pose_dir = root / ("poses" if (root / "poses").is_dir() else "truth")
        self._events = []
        for kind, directory in enumerate((root / "lidar", pose_dir)):
            for path in sorted(directory.glob("*.npz")):
                with np.load(path, allow_pickle=False) as data:
                    # The time field is capture time relative to the fixture origin.
                    self._events.append((float(data["time"]), kind, path))
        self._events.sort()
        if not self._events or not any(kind == 1 for _, kind, _ in self._events):
            raise ValueError("Replay fixture has no camera poses")
        try:
            yield
        finally:
            if self._task is not None:
                self._task.cancel()
                with suppress(asyncio.CancelledError):
                    await self._task
                self._task = None

    @rpc
    async def play(self) -> None:
        if self._task is not None and not self._task.done():
            raise RuntimeError("Replay is already running")
        self._published_images = self._published_scans = 0
        self._task = asyncio.create_task(self._play())

    @rpc
    async def status(self) -> dict[str, Any]:
        task = self._task
        error = (
            task.exception() if task is not None and task.done() and not task.cancelled() else None
        )
        return {
            "running": task is not None and not task.done(),
            "finished": task is not None and task.done(),
            "error": str(error) if error is not None else None,
            "images": self._published_images,
            "scans": self._published_scans,
        }

    async def _play(self) -> None:
        root = Path(self.config.dataset).expanduser()
        rgb_dir = root / ("raw_rgb" if (root / "raw_rgb").is_dir() else "rgb")
        metadata = self._metadata
        camera_frame = metadata.get("frame_id", "camera_head_left_link")
        width, height = metadata["camera_size"]
        info = CameraInfo(
            width=width,
            height=height,
            frame_id=camera_frame,
            K=np.asarray(metadata["camera_K"]).ravel().tolist(),
            D=metadata["camera_D"],
            distortion_model="rational_polynomial",
        )
        origin = self._events[0][0]
        wall_start, clock_start = time.time(), time.monotonic()
        for capture, kind, path in self._events:
            elapsed = (capture - origin) / self.config.speed
            await asyncio.sleep(max(0.0, clock_start + elapsed - time.monotonic()))
            stamp = wall_start + elapsed
            frame = self.config.lidar_frame if kind == 0 else camera_frame
            with np.load(path, allow_pickle=False) as data:
                sensor_pose = Transform.from_matrix(
                    data["pose"],
                    frame_id=self.config.world_frame,
                    child_frame_id=frame,
                    ts=stamp,
                )
                transforms = [sensor_pose]
                if kind == 1:
                    base_pose = Transform.from_matrix(
                        data["base_pose"],
                        frame_id=self.config.world_frame,
                        child_frame_id=self.config.base_frame,
                        ts=stamp,
                    )
                    transforms.append(base_pose)
                self.tf.publish(TFMessage(*transforms))
                # TF and images are separate bus topics; give TF subscribers a turn.
                await asyncio.sleep(0.01)
                if kind == 0:
                    self.body_cleared_cloud.publish(
                        PointCloud2.from_numpy(
                            data["points"],
                            frame_id=frame,
                            timestamp=stamp,
                        )
                    )
                    self._published_scans += 1
                else:
                    self.pointlio_base_pose.publish(
                        PoseStamped(
                            ts=stamp,
                            frame_id=self.config.world_frame,
                            position=base_pose.translation,
                            orientation=base_pose.rotation,
                        )
                    )
                    info.ts = stamp
                    self.head_left_info.publish(info)
                    self.head_left_color.publish(
                        CompressedImage(
                            data=(rgb_dir / path.with_suffix(".jpg").name).read_bytes(),
                            format="jpeg",
                            ts=stamp,
                            frame_id=frame,
                        )
                    )
                    self._published_images += 1
