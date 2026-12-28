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


"""tag36h11 AprilTag detection: camera -> tag measurements, each named by the tag's frame."""

from __future__ import annotations

import re
from typing import TYPE_CHECKING, Any

from pydantic import Field, PositiveFloat, model_validator

from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import In, Out
from dimos.core.tf_module import TfModuleConfig, native_tf_module
from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.std_msgs.String import String
from dimos.msgs.vision_msgs.Detection3DArray import Detection3DArray

if TYPE_CHECKING:
    from dimos.core.coordination.blueprints import BlueprintAtom


class FiducialDetectorConfig(NativeModuleConfig, TfModuleConfig):
    source_dir: str | None = "packages/dimos-perception/crates/dimos-fiducial-detector"
    executable: str = "result/bin/fiducial_detector"
    build_command: str | None = "nix build -L -f ../../../../native/rust dimos-fiducial-detector"
    stdin_config: bool = True

    # Side (m) of the black square of each tag the premap does not hold, by tag id: the tags being mapped
    tag_sizes_m: dict[int, PositiveFloat] = Field(default_factory=dict)
    # Seconds between asks for the map source until it arrives
    map_source_ask_s: float = Field(default=1.0, gt=0.0)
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

    @model_validator(mode="before")
    @classmethod
    def _tag_frames(cls, values: Any) -> Any:
        """``tf_frames_local`` names the camera, ``tf_frames_global`` one ``tag_<id>`` role per named tag; it owns no tf edges."""
        if not isinstance(values, dict):
            return values
        if "camera" not in values.get("tf_frames_local", {}):
            raise ValueError(
                "tf_frames_local needs a 'camera' role: the optical frame tag poses are relative to"
            )
        tags = values.get("tf_frames_global", {})
        bad = sorted(
            role for role in tags if not re.fullmatch(r"tag_(0|[1-9][0-9]*)", role, re.ASCII)
        )
        if bad:
            raise ValueError(f"tf_frames_global roles {bad} are not tag_<id>")
        if values.get("tf_edges"):
            raise ValueError(
                "tf_edges must be empty: sightings go out as detections, and whatever merges them owns the tag's tf edge"
            )
        return values


@native_tf_module
class FiducialDetector(NativeModule):
    """tag36h11 detections from ``image`` or ``video``, one ``Detection3DArray`` per processed frame.

    Each detection's ``id`` is the tag id and ``bbox.center`` its pose in the ``camera`` frame (an optical frame).
    The tag's axes are x right, y up and z out of its face, seen from the front.
    A tag is posed as a tag of its own size, which ``bbox.size`` carries: the premap's for a tag the premap
    holds, the one in ``tag_sizes_m`` for any other. A tag with neither is not reported.
    ``results[0].pose`` carries the same pose with its covariance.
    Each detection's ``id`` is the tag's frame from its ``tag_<id>`` role in ``tf_frames_global``, ``tag_<id>`` without one.
    Nothing goes on tf: a tag seen by several cameras has one owner, whatever merges the sightings (e.g. GSC).
    """

    config: FiducialDetectorConfig

    image: In[Image]
    video: In[CompressedVideo]
    camera_info: In[CameraInfo]
    # The path of the premap in use, empty when there is none: its tag map holds each tag's size
    map_source: In[String]
    map_source_request: Out[String]
    detections: Out[Detection3DArray]

    @classmethod
    def edge_ids_of(cls, atom: BlueprintAtom) -> set[tuple[str, str]]:
        return set()


if TYPE_CHECKING:
    FiducialDetector()
