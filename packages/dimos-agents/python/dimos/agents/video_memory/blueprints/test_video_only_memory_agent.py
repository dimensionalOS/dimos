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

import json
from pathlib import Path
import time

import numpy as np

from dimos.agents.video_memory.blueprints.video_only_memory_agent import (
    video_memory_from_recording,
    video_only_memory_agent,
)
from dimos.agents.video_memory.modules.builder import VideoMemoryBuilder
from dimos.agents.video_memory.modules.recording_source import VideoRecordingSource
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprints import Blueprint, autoconnect
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat


def _module_names(solid: Blueprint) -> set[str]:
    return {atom.name for atom in solid.active_blueprints}


def test_videos_only_blueprint_has_no_pose_or_lidar() -> None:
    solid = video_only_memory_agent.solidify()
    names = _module_names(solid)
    assert "videomemorybuilder" in names
    assert "videomemoryskillcontainer" in names
    assert "agent" in names
    assert "mcpserver" in names
    builder = VideoMemoryBuilder.module_info()
    assert {stream.name for stream in builder.inputs} == {"color_image", "recording_done"}
    stream_names = {stream.name for atom in solid.active_blueprints for stream in atom.streams}
    assert "odom" not in stream_names
    assert "lidar" not in stream_names
    assert "sparse_depth" not in stream_names
    source = (Path(__file__).resolve().parent / "video_only_memory_agent.py").read_text(
        encoding="utf-8"
    )
    assert "LiveGraphBuilder" not in source
    assert "BodyCloudDepth" not in source


def test_recording_blueprint_adds_a_frame_source() -> None:
    solid = video_memory_from_recording.solidify()
    names = _module_names(solid)
    assert "videorecordingsource" in names
    assert "videomemorybuilder" in names
    source = VideoRecordingSource.module_info()
    assert {stream.name for stream in source.inputs} == {"memory_ready"}
    assert {stream.name for stream in source.outputs} == {"color_image", "recording_done"}


def _write_jpeg(path: Path, value: int) -> None:
    rgb = np.full((8, 8, 3), value, dtype=np.uint8)
    path.write_bytes(
        Image.from_numpy(rgb, format=ImageFormat.RGB, ts=0.0).to_jpeg_bytes(quality=80)
    )


def test_recording_blueprint_indexes_frames_after_startup_and_eof(tmp_path: Path) -> None:
    frames_dir = tmp_path / "frames"
    frames_dir.mkdir()
    _write_jpeg(frames_dir / "00000.jpg", 11)
    _write_jpeg(frames_dir / "00001.jpg", 22)
    memory_dir = tmp_path / "memory"
    blueprint = autoconnect(
        VideoRecordingSource.blueprint(frames_dir=str(frames_dir), fps=2.0),
        VideoMemoryBuilder.blueprint(
            persist=True,
            memory_dir=str(memory_dir),
            fps=2.0,
            long_side=16,
            keyframe_group=1,
            keyframes_per_segment=1,
            embed_backend="hash",
        ),
    ).solidify()
    parsed = BlueprintConfigParser(blueprint).parse(
        environ={},
        overrides={"g": {"viewer": "none"}},
    )
    coordinator = ModuleCoordinator.build(blueprint, parsed)
    try:
        builder = coordinator.get_instance(VideoMemoryBuilder)
        deadline = time.monotonic() + 15.0
        snapshot = {"frames": [], "segments": [], "complete": False}
        while time.monotonic() < deadline:
            snapshot = json.loads(builder.library_snapshot())
            if len(snapshot["frames"]) == 2 and snapshot["segments"] and snapshot["complete"]:
                break
            time.sleep(0.05)
        assert len(snapshot["frames"]) == 2
        assert snapshot["segments"]
        assert snapshot["complete"] is True
    finally:
        coordinator.stop()
