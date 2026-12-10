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


"""tag36h11 AprilTag detection: poses in the camera optical frame."""

from __future__ import annotations

from typing import TYPE_CHECKING

from pydantic import Field

from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import In, Out
from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.vision_msgs.Detection3DArray import Detection3DArray


class FiducialDetectorConfig(NativeModuleConfig):
    source_dir: str | None = "dimos/perception/fiducial/rust"
    executable: str = "result/bin/fiducial_detector"
    build_command: str | None = "nix build -L path:."
    stdin_config: bool = True

    # Side of the tags' black square
    tag_size_m: float = Field(gt=0.0)
    # Frames searched whole per second while no tag is in view, by capture time
    search_rate_hz: float = Field(default=2.0, gt=0.0, le=1000.0)
    # Frames detected per second while tags are tracked, by capture time, each in a window around them
    track_rate_hz: float = Field(default=30.0, gt=0.0, le=1000.0)
    # The quad search runs on the frame shrunk by this factor, 1 keeps full resolution
    decimation: int = Field(default=1, ge=1, le=8)
    # Threads per frame, 0 uses one per core
    threads: int = Field(default=1, ge=0, le=64)
    max_hamming: int = Field(default=1, ge=0, le=3)
    # Tags smaller than this mean side in pixels are dropped
    min_side_px: float = Field(default=16.0, ge=0.0, le=10000.0)
    # Tags whose pose reprojects their corners worse than this RMS in pixels are dropped
    max_reprojection_px: float = Field(default=2.0, gt=0.0, le=100.0)
    # How long frames stay at the track rate after the last tag seen, seconds
    track_grace_s: float = Field(default=0.5, gt=0.0)
    # A tracking window reaches at least this far past each tag, pixels
    window_min_margin_px: float = Field(default=64.0, ge=0.0)
    # Video packets waiting for the decoder, more are dropped
    video_queue: int = Field(default=120, ge=1)
    # Seconds between stats lines
    stats_interval_s: float = Field(default=10.0, gt=0.0)
    # Seconds between repeats of the same warning
    warn_interval_s: float = Field(default=5.0, gt=0.0)


class FiducialDetector(NativeModule):
    """tag36h11 detections from ``image`` or ``video``, one ``Detection3DArray`` per processed frame.

    Each detection's ``id`` is the tag id and ``bbox.center`` its pose in the camera optical frame.
    The tag's axes are x right, y up and z out of its face, seen from the front.
    ``results[0].pose`` carries the same pose with its covariance.
    """

    config: FiducialDetectorConfig

    image: In[Image]
    video: In[CompressedVideo]
    camera_info: In[CameraInfo]
    detections: Out[Detection3DArray]


if TYPE_CHECKING:
    FiducialDetector()
