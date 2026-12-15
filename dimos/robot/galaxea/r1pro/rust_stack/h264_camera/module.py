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

"""An R1 Pro camera as hardware H.264, by the native ``r1pro_h264_camera`` module.

V4L2 capture straight into NvBufSurfaces, VIC colour conversion and NVENC encode through ``jetson-h264``
(NVIDIA's libraries dlopen'd, no GStreamer), published as foxglove ``CompressedVideo`` (format ``h264``, one
Annex-B access unit per message, SPS/PPS before each IDR). The gateway's ``dimos_lcm_compressed_video`` codec and
the rerun bridge both take it. Needs ``/dev/v4l2-nvenc`` access (the ``video`` group) and the L4T R36.3.0 the
encoder checks for.

Building before ``jetson-h264`` is published (cargo, from ``rust/``, into the repo root's ``target/``), against a local checkout of it::

    GIT_CONFIG_COUNT=1 GIT_CONFIG_KEY_0=url.file://$HOME/repos/jetson-h264.insteadOf \\
        GIT_CONFIG_VALUE_0=https://github.com/jeff-hykin/jetson-h264 CARGO_NET_GIT_FETCH_WITH_CLI=true \\
        cargo zigbuild --release --target aarch64-unknown-linux-gnu.2.31
"""

from __future__ import annotations

from typing import TYPE_CHECKING

from pydantic import Field

from dimos.core.core import rpc
from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import Out
from dimos.hardware.sensors.camera.utils.fsync_trigger import trigger_gmsl_cameras
from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.robot.galaxea.r1pro.head_cameras import (
    HEAD_FOURCC,
    HEAD_FPS,
    HEAD_HEIGHT,
    HEAD_LEFT_FRAME,
    HEAD_LEFT_V4L2,
    HEAD_TRIGGER_LINKS,
    HEAD_WIDTH,
)


class R1ProH264CameraConfig(NativeModuleConfig):
    source_dir: str | None = "dimos/robot/galaxea/r1pro/rust_stack/h264_camera/rust"
    executable: str = "result/bin/r1pro_h264_camera"
    build_command: str | None = (
        "nix build -L -f ../../../../../../../native/rust dimos-r1pro-h264-camera"
    )
    stdin_config: bool = True
    base_fields: frozenset[str] = frozenset({"frame_id"})

    device: str = HEAD_LEFT_V4L2
    width: int = Field(default=HEAD_WIDTH, ge=160, le=4096)
    height: int = Field(default=HEAD_HEIGHT, ge=64, le=4096)
    fourcc: str = Field(default=HEAD_FOURCC, min_length=4, max_length=4)
    fps: int = Field(default=int(HEAD_FPS), ge=1, le=240)
    frame_id: str = HEAD_LEFT_FRAME
    # The gateway's 1920x1080 H.264 target (relay_bridge topic_profiles VIDEO_BITRATES).
    bitrate_bps: int = Field(default=4_500_000, ge=100_000)
    # Nothing asks this encoder for a keyframe, so a viewer joining mid-stream waits up to this long for a picture.
    keyframe_interval_s: float = Field(default=1.0, gt=0)
    zero_copy: bool = True
    # jetson-h264's harness default (examples/v4l2_to_h264.rs).
    capture_buffers: int = Field(default=4, ge=2, le=32)
    # Seconds without a frame before the camera is reopened; raise it for a camera slower than 1 fps.
    frame_timeout_s: float = Field(default=2.0, gt=0)
    # Seconds between tries on a busy camera (a missing one is waited for); lower it to grab a freed camera sooner.
    retry_s: float = Field(default=3.0, ge=0.1, le=60.0)
    # Stamps further than this from dequeue are on another clock (head cams run ~14.5 s off); raise if frames lag more.
    max_stamp_offset_s: float = Field(default=1.0, gt=0)
    # Frames between encode/latency log lines (300 = every 10 s at 30 fps); lower it while debugging.
    stats_every_frames: int = Field(default=300, ge=1)


class R1ProH264Camera(NativeModule):
    """Publish a V4L2 camera as hardware H.264 ``CompressedVideo`` stamped with the driver's capture time."""

    config: R1ProH264CameraConfig

    video: Out[CompressedVideo]


class R1ProHeadH264Camera(R1ProH264Camera):
    """A head eye: arms the GMSL frame-sync trigger first, as ``head_cameras.HeadLeftCamera`` does."""

    @rpc
    def start(self) -> None:
        trigger_gmsl_cameras(int(self.config.fps), HEAD_TRIGGER_LINKS)
        super().start()


if TYPE_CHECKING:
    R1ProH264Camera()
