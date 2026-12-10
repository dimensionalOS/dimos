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


"""tag36h11 AprilTag detection: poses in the camera optical frame, and on tf for the tags given a frame."""

from __future__ import annotations

import re
from typing import TYPE_CHECKING, Any

from pydantic import Field, model_validator

from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.core.stream import In, Out
from dimos.core.tf_module import TfModuleConfig, native_tf_module
from dimos.msgs.foxglove_msgs.CompressedVideo import CompressedVideo
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image
from dimos.msgs.vision_msgs.Detection3DArray import Detection3DArray

if TYPE_CHECKING:
    from dimos.core.coordination.blueprints import BlueprintAtom


class FiducialDetectorConfig(NativeModuleConfig, TfModuleConfig):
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

    @model_validator(mode="before")
    @classmethod
    def _tag_edges(cls, values: Any) -> Any:
        """``tf_frames_local`` names the camera, ``tf_frames_global`` one ``tag_<id>`` role per tag put on tf; the edges follow from them."""
        if not isinstance(values, dict):
            return values
        if "camera" not in values.get("tf_frames_local", {}):
            raise ValueError(
                "tf_frames_local needs a 'camera' role: the optical frame tag poses are relative to"
            )
        tags = values.get("tf_frames_global", {})
        bad = sorted(role for role in tags if not re.fullmatch(r"tag_\d+", role))
        if bad:
            raise ValueError(f"tf_frames_global roles {bad} are not tag_<id>")
        edges = camera_to_tag_edges(tags)
        if values.get("tf_edges") and sorted(map(tuple, values["tf_edges"])) != edges:
            raise ValueError(f"tf_edges follow from the tag frames ({edges}); leave them unset")
        return {**values, "tf_edges": edges}


def camera_to_tag_edges(tags: dict[str, str]) -> list[tuple[str, str]]:
    """(camera role, tag role) for every tag that has a frame."""
    return [("camera", role) for role in sorted(tags)]


@native_tf_module
class FiducialDetector(NativeModule):
    """tag36h11 detections from ``image`` or ``video``, one ``Detection3DArray`` per processed frame.

    Each detection's ``id`` is the tag id and ``bbox.center`` its pose in the ``camera`` frame (an optical frame).
    The tag's axes are x right, y up and z out of its face, seen from the front.
    ``results[0].pose`` carries the same pose with its covariance.
    A tag with a ``tag_<id>`` role in ``tf_frames_global`` is also published on tf, camera -> tag.
    """

    config: FiducialDetectorConfig

    image: In[Image]
    video: In[CompressedVideo]
    camera_info: In[CameraInfo]
    detections: Out[Detection3DArray]

    @classmethod
    def edge_ids_of(cls, atom: BlueprintAtom) -> set[tuple[str, str]]:
        # The blueprint checks see the kwargs, not the validated config, so derive the edges here too.
        frames = cls.frame_ids_of(atom)
        return {
            (frames[parent], frames[child])
            for parent, child in camera_to_tag_edges(atom.kwargs["tf_frames_global"])
        }


if TYPE_CHECKING:
    FiducialDetector()
