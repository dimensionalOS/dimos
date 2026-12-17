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
pose in the live frame, with its covariance.
"""

from __future__ import annotations

from typing import Any

import reactivex as rx
from reactivex import operators as ops

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.mapping.relocalization.fiducial_relocalizer import FiducialConfig, FiducialRelocalizer
from dimos.mapping.relocalization.fusion import RelocalizationEstimate, pose_message
from dimos.mapping.relocalization.utils import MapSource, sightings_of, source_fiducials
from dimos.msgs.std_msgs.String import String
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.msgs.vision_msgs.Detection3DArray import Detection3DArray
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# Seconds between asks for the map source until it arrives
_MAP_SOURCE_ASK_S = 1.0


class Config(ModuleConfig):
    # Frame sightings are kept in, the odometry frame no fix moves
    live_frame: str = "world"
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
        self._has_tag_map = False
        self._fiducials: FiducialRelocalizer | None = None
        # Frames with tags since the last solve, and those of them with no tf at their stamp
        self._tag_frames = 0
        self._tag_frames_without_tf = 0

    @rpc
    def start(self) -> None:
        super().start()
        self.register_disposable(
            rx.timer(0.0, _MAP_SOURCE_ASK_S)
            .pipe(ops.take_while(lambda _: not self._has_tag_map))
            .subscribe(lambda _: self.map_source_request.publish(String("")))
        )

    async def handle_map_source(self, source: MapSource) -> None:
        if self._has_tag_map:
            return
        self._has_tag_map = True
        tags = source_fiducials(source)
        if not tags:
            logger.info("relocalize tags: off, the map has no tags")
            return
        logger.info(f"relocalize tags: on, the map has tags {sorted(tags)}")
        self._fiducials = FiducialRelocalizer(tags, self.config.fiducials)
        interval = self.config.solve_interval_s
        throttle = [ops.throttle_first(interval)] if interval > 0 else []
        self.register_disposable(
            self.detections.observable()  # type: ignore[no-untyped-call]
            .pipe(ops.do_action(self._on_detections), *throttle)
            .subscribe(self._solve)
        )

    def _on_detections(self, msg: Detection3DArray) -> None:
        """Hand each detected tag to the estimator, placed in the live frame by the tf at the frame's stamp."""
        assert self._fiducials is not None
        if not msg.detections_length:
            return
        self._tag_frames += 1
        found = sightings_of(
            msg, self.tfbuffer, self.config.live_frame, self.config.fiducials.tf_tolerance_s
        )
        if found is None:
            self._tag_frames_without_tf += 1
            return
        for sighting in found:
            self._fiducials.add(sighting)

    def _solve(self, msg: Detection3DArray) -> None:
        assert self._fiducials is not None
        frames, without_tf = self._tag_frames, self._tag_frames_without_tf
        self._tag_frames = self._tag_frames_without_tf = 0
        if without_tf:
            logger.warning(
                f"tags: {without_tf} of {frames} frames skipped, no transform from "
                f"{msg.frame_id!r} to {self.config.live_frame!r} at their stamp"
            )
        live_to_map = self._fiducials.solve()
        covariance = self._fiducials.covariance
        if live_to_map is None or covariance is None:
            return
        logger.info(f"relocalize tags: tags={self._fiducials.used}")
        self.relocalization_estimate.publish(
            RelocalizationEstimate(
                pose_message(live_to_map, covariance), self.config.wrong_place_chance
            )
        )
