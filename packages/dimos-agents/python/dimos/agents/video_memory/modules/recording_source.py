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

from pathlib import Path
import threading
from typing import Any

import av
from reactivex.disposable import Disposable

from dimos.agents.video_memory.config import DEFAULT_LIBRARY_CONFIG, VideoMemoryLibraryConfig
from dimos.agents.video_memory.frames import (
    JPEG_SUFFIXES,
    RECORDING_STAMP_ORIGIN_S,
    iter_frame_dir,
    iter_video_frames,
)
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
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
    memory_ready: In[bool]
    recording_done: Out[bool]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._stop = threading.Event()
        self._ready = threading.Event()
        self._thread: threading.Thread | None = None
        self._error: BaseException | None = None

    def _library_config(self) -> VideoMemoryLibraryConfig:
        return DEFAULT_LIBRARY_CONFIG.with_overrides(
            fps=self.config.fps,
            extract_tool=self.config.extract_tool,
            long_side=self.config.long_side,
            jpeg_quality=self.config.jpeg_quality,
            keyframe_group=self.config.keyframe_group,
        )

    def _require_recording(self) -> None:
        if self.config.frames_dir:
            root = Path(self.config.frames_dir)
            if not root.is_dir():
                raise FileNotFoundError(self.config.frames_dir)
            if not any(
                path.is_file() and path.suffix.lower() in JPEG_SUFFIXES for path in root.iterdir()
            ):
                raise ValueError(f"no JPEG frames in {self.config.frames_dir}")
            return
        if self.config.video_path:
            if not Path(self.config.video_path).is_file():
                raise FileNotFoundError(self.config.video_path)
            with av.open(self.config.video_path):
                pass
            return
        raise ValueError("frames_dir or video_path is required")

    @rpc
    def start(self) -> None:
        self._require_recording()
        super().start()
        self._stop.clear()
        self._ready.clear()
        self._error = None
        self.register_disposable(Disposable(self.memory_ready.subscribe(self._on_ready)))
        self._thread = threading.Thread(
            target=self._publish_when_ready,
            name="video-recording-source",
            daemon=True,
        )
        self._thread.start()

    @rpc
    def stop(self) -> None:
        self._stop.set()
        self._ready.set()
        thread = self._thread
        if thread is not None:
            thread.join(timeout=4.0)
        self._thread = None
        super().stop()
        if self._error is not None:
            raise self._error

    def publish_recording(self) -> int:
        """Publish every sampled frame. Tests call this without a worker loop."""
        return self._publish_recording()

    def _on_ready(self, ready: bool) -> None:
        if ready:
            self._ready.set()

    def _publish_when_ready(self) -> None:
        while not self._stop.is_set():
            if self._ready.wait(0.1):
                break
        if self._stop.is_set():
            return
        try:
            self._publish_recording()
            if not self._stop.is_set():
                self.recording_done.publish(True)
        except Exception as error:
            self._error = error

    def _publish_recording(self) -> int:
        config = self._library_config()
        if self.config.frames_dir:
            frames = iter_frame_dir(self.config.frames_dir, config)
        elif self.config.video_path:
            frames = iter_video_frames(self.config.video_path, config)
        else:
            raise ValueError("frames_dir or video_path is required")
        count = 0
        for stamp, image in frames:
            if self._stop.is_set():
                break
            image.ts = stamp + RECORDING_STAMP_ORIGIN_S
            self.color_image.publish(image)
            count += 1
        return count
