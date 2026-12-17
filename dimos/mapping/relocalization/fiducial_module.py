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

"""Tag relocalization: place the map from sightings of the tags in its tag map.

Loads the tag map from the map file ``PremapModule`` names, takes ``detections`` from a
``FiducialDetector``, and publishes each solve as a ``relocalization_estimate``: the map's
pose in the live frame, with its covariance. Each tag's side comes from the map, so a detector
set to another side still places the map correctly.
"""

from __future__ import annotations

import math
from typing import Any

from reactivex import operators as ops

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.mapping.relocalization.fiducial_relocalizer import FiducialConfig, FiducialRelocalizer
from dimos.mapping.relocalization.fusion import RelocalizationEstimate, pose_message
from dimos.mapping.relocalization.utils import (
    MapSource,
    ask_for_map_source,
    at_most_every,
    sightings_of,
    source_fiducials,
)
from dimos.msgs.std_msgs.String import String
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.msgs.vision_msgs.Detection3DArray import Detection3DArray
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


class Config(ModuleConfig):
    # Least time (s) from one solve to the next, 0 solves on every detections message
    solve_interval_s: float = 1.0
    # Chance (0-1) that a solve is in the wrong place altogether: a tag id names its place
    wrong_place_chance: float = 0.001
    fiducials: FiducialConfig = FiducialConfig()


class FiducialRelocalization(Module):
    """Tracks detections of mapped tags and publishes where they put the map."""

    config: Config
    tf: In[TFMessage]
    map_source: In[MapSource]
    map_source_request: Out[String]
    # Tags in the camera optical frame their header names, as FiducialDetector publishes them
    detections: In[Detection3DArray]
    relocalization_estimate: Out[RelocalizationEstimate]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._has_map_source = False
        # The odometry frame sightings are kept in, as the map source names it
        self._live_frame = ""
        self._fiducials: FiducialRelocalizer | None = None
        self._tag_sizes: dict[str, float] = {}
        self._resized: set[str] = set()
        # Frames with tags since the last solve, and those of them with no tf at their stamp
        self._tag_frames = 0
        self._tag_frames_without_tf = 0

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(
            ask_for_map_source(self.map_source_request, lambda: self._has_map_source)
        )

    async def handle_map_source(self, source: MapSource) -> None:
        if self._has_map_source:
            return
        self._has_map_source = True
        self._live_frame = source.live_frame
        tags, self._tag_sizes = source_fiducials(source)
        if not tags:
            logger.info("relocalize tags: off, the map has no tags")
            return
        logger.info("relocalize tags: on", tags=sorted(tags))
        self._fiducials = FiducialRelocalizer(tags, self.config.fiducials)
        self.register_disposable(
            self.detections.observable()
            .pipe(
                ops.do_action(self._on_detections),
                *at_most_every(self.config.solve_interval_s),
            )
            .subscribe(self._solve)
        )

    def _on_detections(self, msg: Detection3DArray) -> None:
        """Hand each detected tag to the estimator, placed in the live frame by the tf at the frame's stamp."""
        assert self._fiducials is not None
        if not msg.detections_length:
            return
        self._tag_frames += 1
        self._warn_of_other_sizes(msg)
        found = sightings_of(
            msg,
            self.tfbuffer,
            self._live_frame,
            self.config.fiducials.tf_tolerance_s,
            self._tag_sizes,
        )
        if found is None:
            self._tag_frames_without_tf += 1
            return
        for sighting in found:
            self._fiducials.add(sighting)

    def _warn_of_other_sizes(self, msg: Detection3DArray) -> None:
        """Say once per tag that the detector assumes another side than the map gives it."""
        for detection in msg.detections[: msg.detections_length]:
            side = self._tag_sizes.get(detection.id)
            assumed = detection.bbox.size.x
            if side is None or detection.id in self._resized or math.isclose(side, assumed):
                continue
            self._resized.add(detection.id)
            logger.warning(
                "tags: the detector assumes another tag side than the map, using the map's",
                tag=detection.id,
                detector_side_m=assumed,
                map_side_m=side,
            )

    def _solve(self, msg: Detection3DArray) -> None:
        assert self._fiducials is not None
        frames, without_tf = self._tag_frames, self._tag_frames_without_tf
        self._tag_frames = self._tag_frames_without_tf = 0
        if without_tf:
            logger.warning(
                "tags: frames skipped, no transform to the live frame at their stamp",
                skipped=without_tf,
                frames=frames,
                frame=msg.frame_id,
                live_frame=self._live_frame,
            )
        solved = self._fiducials.solve()
        if solved is None:
            return
        logger.info("relocalize tags: solved", tags=solved.used)
        self.relocalization_estimate.publish(
            RelocalizationEstimate(
                pose_message(solved.transform, solved.covariance), self.config.wrong_place_chance
            )
        )
