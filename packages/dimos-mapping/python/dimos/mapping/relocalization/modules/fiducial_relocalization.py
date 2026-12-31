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

from reactivex import operators as ops

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.mapping.relocalization.fiducial_relocalizer import FiducialConfig, FiducialRelocalizer
from dimos.mapping.relocalization.fusion import RelocalizationEstimate, pose_message
from dimos.mapping.relocalization.utils import (
    ask_for_map_source,
    premap_fiducials,
    sightings_of,
)
from dimos.msgs.std_msgs.String import String
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.msgs.vision_msgs.Detection3DArray import Detection3DArray
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


class Config(ModuleConfig):
    # The odometry frame, which no fix moves: sightings are kept in it
    live_frame: str = "world"
    # The robot frame odometry places in live_frame. Every frame from it to the camera is taken as fixed to it
    body_frame: str = "base_link"
    # The robot's pose in the live frame must be stamped within this of the detection (s)
    tf_tolerance_s: float = 0.05
    # The camera's mount on the robot is fixed and may be published slowly: its tf may be this far from the detection (s)
    mount_tf_tolerance_s: float = 5.0
    # A sighting's turn rate is the robot's turn over this long (s) before it
    turn_span_s: float = 0.1
    # Least time (s) from one solve to the next, 0 solves on every detections message
    solve_interval_s: float = 1.0
    # Chance (0-1) that a solve is in the wrong place altogether: a tag id names its place
    wrong_place_chance: float = 0.001
    fiducials: FiducialConfig = FiducialConfig()


class FiducialRelocalization(Module):
    """Tracks detections of mapped tags and publishes where they put the map."""

    config: Config
    tf: In[TFMessage]
    map_source: In[String]
    map_source_request: Out[String]
    # Tags in the camera optical frame their header names, as FiducialDetector publishes them
    detections: In[Detection3DArray]
    relocalization_estimate: Out[RelocalizationEstimate]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._has_map_source = False
        self._fiducials: FiducialRelocalizer | None = None
        # Frames with tags since the last solve, and those of them with no tf at their stamp
        self._tag_frames = 0
        self._tag_frames_without_tf = 0

    @rpc
    def start(self) -> None:
        super().start()
        # Built now, so tf sent before the first detection is already buffered
        self.tfbuffer  # noqa: B018
        self.register_disposable(
            ask_for_map_source(self.map_source_request, lambda: self._has_map_source)
        )

    async def handle_map_source(self, source: String) -> None:
        """Load the tag map from the path *source* holds, the first time it arrives."""
        if self._has_map_source:
            return
        self._has_map_source = True
        tags = premap_fiducials(source.data) if source.data else {}
        if not tags:
            logger.info("relocalize tags: off, the map has no tags")
            return
        logger.info("relocalize tags: on", tags=sorted(tags))
        self._fiducials = FiducialRelocalizer(tags, self.config.fiducials)
        interval = self.config.solve_interval_s
        # The latest frame of each interval, so the sightings of a tag seen only briefly are still solved
        paced = [ops.sample(interval)] if interval > 0 else []
        self.register_disposable(
            self.detections.observable()
            .pipe(ops.do_action(self._on_detections), *paced)
            .subscribe(self._solve_or_drop)
        )

    def _on_detections(self, msg: Detection3DArray) -> None:
        """Hand each detected tag to the estimator, placed in the live frame by the tf at the frame's stamp."""
        assert self._fiducials is not None
        if not msg.detections_length:
            return
        self._tag_frames += 1
        found = sightings_of(
            msg,
            self.tfbuffer,
            self.config.live_frame,
            self.config.body_frame,
            self.config.tf_tolerance_s,
            self.config.mount_tf_tolerance_s,
            self.config.turn_span_s,
        )
        if found is None:
            self._tag_frames_without_tf += 1
            return
        for sighting in found:
            self._fiducials.add(sighting)

    def _solve_or_drop(self, msg: Detection3DArray) -> None:
        """Solve on *msg*. A solve that raises is dropped, so the detections after it are still solved."""
        try:
            self._solve(msg)
        except Exception:
            logger.exception("relocalize tags: solve dropped, it raised")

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
                live_frame=self.config.live_frame,
            )
        solved = self._fiducials.solve()
        if solved is None:
            return
        logger.info("relocalize tags: solved", tags=solved.used)
        self.relocalization_estimate.publish(
            RelocalizationEstimate(pose_message(solved.fix), self.config.wrong_place_chance)
        )
