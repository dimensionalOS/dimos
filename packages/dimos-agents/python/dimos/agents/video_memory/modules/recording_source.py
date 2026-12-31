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

"""Publish recording frames or a video file as ``color_image``."""

from __future__ import annotations

import threading
from typing import Any

from dimos.agents.video_memory.config import DEFAULT_LIBRARY_CONFIG, VideoMemoryLibraryConfig
from dimos.agents.video_memory.frames import iter_frame_dir, iter_video_frames
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import Out
from dimos.msgs.sensor_msgs.Image import Image


class VideoRecordingSourceConfig(ModuleConfig):
    video_path: str | None = None
    frames_dir: str | None = None
    fps: float = DEFAULT_LIBRARY_CONFIG.fps
    extract_tool: str = DEFAULT_LIBRARY_CONFIG.extract_tool
    long_side: int = DEFAULT_LIBRARY_CONFIG.long_side
    jpeg_quality: int = DEFAULT_LIBRARY_CONFIG.jpeg_quality
    keyframe_group: int = DEFAULT_LIBRARY_CONFIG.keyframe_group


class VideoRecordingSource(Module):
    """Turn a video file or a directory of frames into ``color_image``."""

    config: VideoRecordingSourceConfig

    color_image: Out[Image]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def _library_config(self) -> VideoMemoryLibraryConfig:
        return DEFAULT_LIBRARY_CONFIG.with_overrides(
            fps=self.config.fps,
            extract_tool=self.config.extract_tool,
            long_side=self.config.long_side,
            jpeg_quality=self.config.jpeg_quality,
            keyframe_group=self.config.keyframe_group,
        )

    @rpc
    def start(self) -> None:
        super().start()
        self._stop.clear()
        if not self.config.video_path and not self.config.frames_dir:
            return
        self._thread = threading.Thread(
            target=self._publish_recording,
            name="video-recording-source",
            daemon=True,
        )
        self._thread.start()

    @rpc
    def stop(self) -> None:
        self._stop.set()
        thread = self._thread
        if thread is not None:
            thread.join(timeout=4.0)
        self._thread = None
        super().stop()

    def publish_recording(self) -> int:
        """Publish every sampled frame. Tests call this without a worker loop."""
        return self._publish_recording()

    def _publish_recording(self) -> int:
        config = self._library_config()
        if self.config.frames_dir:
            frames = iter_frame_dir(self.config.frames_dir, config)
        elif self.config.video_path:
            frames = iter_video_frames(self.config.video_path, config)
        else:
            return 0
        count = 0
        for stamp, image in frames:
            if self._stop.is_set():
                break
            image.ts = stamp
            self.color_image.publish(image)
            count += 1
        return count
