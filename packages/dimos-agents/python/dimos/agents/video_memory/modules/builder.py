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

"""Build a videos-only memory from a color stream or a recording."""

from __future__ import annotations

import json
from pathlib import Path
import threading
from typing import Any, Literal

from reactivex.disposable import Disposable

from dimos.agents.video_memory.captions import CaptionFn
from dimos.agents.video_memory.config import (
    DEFAULT_LIBRARY_CONFIG,
    VideoMemoryLibraryConfig,
    load_library_config,
)
from dimos.agents.video_memory.embed import VectorEmbedder
from dimos.agents.video_memory.frames import iter_frame_dir, iter_video_frames, should_sample
from dimos.agents.video_memory.library import VideoMemoryLibrary, resolve_memory_dir
from dimos.agents.video_memory.lookup import retrieve_for_question
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.sensor_msgs.Image import Image


class VideoMemoryBuilderConfig(ModuleConfig):
    fps: float = DEFAULT_LIBRARY_CONFIG.fps
    long_side: int = DEFAULT_LIBRARY_CONFIG.long_side
    jpeg_quality: int = DEFAULT_LIBRARY_CONFIG.jpeg_quality
    keyframe_group: int = DEFAULT_LIBRARY_CONFIG.keyframe_group
    extract_tool: str = DEFAULT_LIBRARY_CONFIG.extract_tool
    segment_s: float = DEFAULT_LIBRARY_CONFIG.segment_s
    keyframes_per_segment: int = DEFAULT_LIBRARY_CONFIG.keyframes_per_segment
    max_entries: int = DEFAULT_LIBRARY_CONFIG.max_entries
    summary_max_words: int = DEFAULT_LIBRARY_CONFIG.summary_max_words
    times_unit: str = DEFAULT_LIBRARY_CONFIG.times_unit
    retrieve_k: int = DEFAULT_LIBRARY_CONFIG.retrieve_k
    look_frames_max: int = DEFAULT_LIBRARY_CONFIG.look_frames_max
    look_budget: int = DEFAULT_LIBRARY_CONFIG.look_budget
    rrf_offset: int = DEFAULT_LIBRARY_CONFIG.rrf_offset
    fts_tokenize: str = DEFAULT_LIBRARY_CONFIG.fts_tokenize
    text_model: str = DEFAULT_LIBRARY_CONFIG.text_model
    image_model: str = DEFAULT_LIBRARY_CONFIG.image_model
    text_max_length: int = DEFAULT_LIBRARY_CONFIG.text_max_length
    image_query_max_length: int = DEFAULT_LIBRARY_CONFIG.image_query_max_length
    vector_file: str = DEFAULT_LIBRARY_CONFIG.vector_file
    embed_backend: Literal["auto", "local", "hash"] = DEFAULT_LIBRARY_CONFIG.embed_backend
    hash_dim: int = DEFAULT_LIBRARY_CONFIG.hash_dim
    persist: bool = True
    memory_dir: str | None = None
    config_path: str | None = None


def library_config_from_module(config: VideoMemoryBuilderConfig) -> VideoMemoryLibraryConfig:
    if config.config_path:
        return load_library_config(config.config_path)
    return DEFAULT_LIBRARY_CONFIG.with_overrides(
        fps=config.fps,
        long_side=config.long_side,
        jpeg_quality=config.jpeg_quality,
        keyframe_group=config.keyframe_group,
        extract_tool=config.extract_tool,
        segment_s=config.segment_s,
        keyframes_per_segment=config.keyframes_per_segment,
        max_entries=config.max_entries,
        summary_max_words=config.summary_max_words,
        times_unit=config.times_unit,
        retrieve_k=config.retrieve_k,
        look_frames_max=config.look_frames_max,
        look_budget=config.look_budget,
        rrf_offset=config.rrf_offset,
        fts_tokenize=config.fts_tokenize,
        text_model=config.text_model,
        image_model=config.image_model,
        text_max_length=config.text_max_length,
        image_query_max_length=config.image_query_max_length,
        vector_file=config.vector_file,
        embed_backend=config.embed_backend,
        hash_dim=config.hash_dim,
    )


class VideoMemoryBuilder(Module):
    """Sample ``color_image``, segment it, and keep a videos-only index."""

    config: VideoMemoryBuilderConfig

    color_image: In[Image]
    recording_done: In[bool]
    memory_ready: Out[bool]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._library_config = library_config_from_module(self.config)
        self._memory_dir = resolve_memory_dir(self.config.memory_dir)
        self._library = VideoMemoryLibrary(
            self._library_config,
            self._memory_dir,
            persist=self.config.persist,
        )
        self._last_kept_ts: float | None = None
        self._sample_lock = threading.RLock()
        self._session_open = threading.Event()
        self._library_opened = threading.Event()
        self._recording_done = threading.Event()
        self._ready_stop = threading.Event()
        self._ready_thread: threading.Thread | None = None

    def set_captioner(self, captioner: CaptionFn | None) -> None:
        self._library.set_captioner(captioner)

    def set_embedder(self, embedder: VectorEmbedder | None) -> None:
        self._library.set_embedder(embedder)

    @rpc
    def start(self) -> None:
        super().start()
        if self.config.persist:
            self._library.restore()
        self._last_kept_ts = None
        self._recording_done.clear()
        self._library_opened.set()
        self._session_open.set()
        self.register_disposable(Disposable(self.color_image.subscribe(self._on_color)))
        self.register_disposable(Disposable(self.recording_done.subscribe(self._on_recording_done)))
        self._ready_stop.clear()
        self._ready_thread = threading.Thread(
            target=self._announce_ready,
            name="video-memory-ready",
            daemon=True,
        )
        self._ready_thread.start()

    @rpc
    def stop(self) -> None:
        self._session_open.clear()
        self._ready_stop.set()
        thread = self._ready_thread
        if thread is not None:
            thread.join(timeout=2.0)
        self._ready_thread = None
        try:
            # A stop before start must not overwrite an index that was never restored.
            if self._library_opened.is_set():
                self._library.finish()
        finally:
            self._library_opened.clear()
            super().stop()

    def ingest_image(self, image: Image, *, already_sampled: bool = False) -> int | None:
        """Sample one frame. Tests call this without starting transports."""
        with self._sample_lock:
            if not already_sampled and not should_sample(
                float(image.ts), self._last_kept_ts, self._library_config
            ):
                return None
            frame_id = self._library.ingest_image(image)
            self._last_kept_ts = float(image.ts)
            return frame_id

    def _on_color(self, image: Image) -> None:
        if not self._session_open.is_set():
            return
        self.ingest_image(image)
        if self._recording_done.is_set():
            self._library.finish()

    def _on_recording_done(self, done: bool) -> None:
        if done and self._session_open.is_set():
            self._recording_done.set()
            self._library.finish()

    def _announce_ready(self) -> None:
        while not self._ready_stop.is_set():
            self.memory_ready.publish(True)
            if self._ready_stop.wait(0.2):
                break

    @rpc
    def ingest_frames_dir(self, directory: str) -> str:
        count = 0
        with self._sample_lock:
            self._last_kept_ts = None
            for stamp, image in iter_frame_dir(directory, self._library_config):
                image.ts = stamp
                if self.ingest_image(image, already_sampled=True) is not None:
                    count += 1
        self._library.finish()
        return json.dumps({"frames": count, "memory_dir": str(self._memory_dir)})

    @rpc
    def ingest_video(self, path: str) -> str:
        count = 0
        with self._sample_lock:
            self._last_kept_ts = None
            for stamp, image in iter_video_frames(path, self._library_config):
                image.ts = stamp
                if self.ingest_image(image, already_sampled=True) is not None:
                    count += 1
        self._library.finish()
        return json.dumps({"frames": count, "memory_dir": str(self._memory_dir)})

    @rpc
    def finish_library(self) -> str:
        self._library.finish()
        return self.library_snapshot()

    @rpc
    def library_snapshot(self) -> str:
        return json.dumps(self._library.snapshot())

    @rpc
    def search_memory(self, text: str, k: int = 0) -> str:
        limit = self._library_config.retrieve_k if k <= 0 else k
        return json.dumps(self._library.search(text, k=limit))

    @rpc
    def look_memory_frames(self, frame_ids: list[int] | None = None, k: int = 0) -> str:
        limit = self._library_config.look_frames_max if k <= 0 else k
        rows = self._library.look_frames(frame_ids=frame_ids, k=limit)
        public = [
            {"frame_id": row.get("frame_id"), "t": row.get("t"), "error": row.get("error")}
            for row in rows
        ]
        return json.dumps(public)

    @rpc
    def frame_jpeg_b64(self, frame_id: int) -> str:
        return self._library.frame_jpeg_b64(frame_id)

    @rpc
    def retrieve_question(self, question: str) -> str:
        payload = retrieve_for_question(self._library, question)
        public = dict(payload)
        public.pop("images", None)
        return json.dumps(public)

    @property
    def library(self) -> VideoMemoryLibrary:
        return self._library

    @property
    def library_config(self) -> VideoMemoryLibraryConfig:
        return self._library_config

    @property
    def memory_dir(self) -> Path:
        return self._memory_dir
