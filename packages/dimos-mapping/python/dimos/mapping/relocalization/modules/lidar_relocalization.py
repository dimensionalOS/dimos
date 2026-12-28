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

"""Lidar relocalization: match the live cloud against the premap and publish where the map is.

Loads the premap from the map file ``PremapModule`` names and publishes each accepted match as
a ``relocalization_estimate``: the map's pose in the live cloud's frame, with its covariance.
The first match searches the whole premap. With ``relocalize_once`` off every later one
refines the fused fix by ICP.
"""

from __future__ import annotations

import threading
import time
from typing import Any, Literal, NamedTuple, cast

import numpy as np
from numpy.typing import NDArray
from pydantic import Field
from reactivex import Observable, Subject, operators as ops

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.mapping.relocalization.cloud_relocalizer import (
    MID360,
    CloudRelocalizer,
    RelocalizeConfig,
)
from dimos.mapping.relocalization.fusion import (
    MapFix,
    RelocalizationEstimate,
    pose_message,
    read_pose,
    reexpressed,
)
from dimos.mapping.relocalization.utils import (
    LiveMap,
    ask_for_map_source,
    load_premap,
    moved,
    window,
)
from dimos.msgs.geometry_msgs.PoseWithCovarianceStamped import PoseWithCovarianceStamped
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.Float32 import Float32
from dimos.msgs.std_msgs.String import String
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.utils.logging_config import setup_logger
from dimos.utils.reactive import at_most_every, backpressure

logger = setup_logger()


class Config(ModuleConfig):
    # The odometry frame, which no fix moves: live clouds are kept in it
    live_frame: str = "world"
    # Stop attempting once there is a fix. Otherwise every later attempt refines the fused
    # fix by ICP alone, and with local_map matches only its non-premap voxels (needs the premap bit)
    relocalize_once: bool = True
    # Live cloud to match against the premap: the ray tracer's local_map, or a window of lidar scans
    live_cloud: Literal["local_map", "lidar"] = "local_map"
    # local_map or lidar_live_map: skip live clouds sparser than this, too small a patch to match
    min_local_points: int = 20_000
    # Seconds live clouds may stay under min_local_points (normal while the map builds) before that warns, once
    sparse_cloud_grace_s: float = 10.0
    # Rig preset to align with, see cloud_relocalizer.PRESETS
    relocalize: RelocalizeConfig = MID360
    # relocalize_once off, lidar: fold the scans into the kept live map and match that, not the preset's window of scans
    lidar_live_map: bool = False
    # relocalize_once off, local_map or lidar_live_map: the kept live map's voxel edge (m)
    live_voxel_m: float = 0.1
    # ... match kept live points within this xy distance (m) of the robot, 0 matches them all
    match_radius_m: float = 30.0
    # ... lidar_live_map: attempt once each of these frames added a scan (one attempt per rig sweep), every scan when empty
    attempt_after_frames: list[str] = []
    # ... and only on every Nth such sweep (a count, not a timer), 1 attempts on every one
    attempt_every_sweeps: int = Field(default=1, ge=1)
    # ... a frame that has added no scan for this long (s) no longer holds the attempts back: one live lidar still paces them
    silent_frame_after_s: float = Field(default=3.0, gt=0)
    # ... lidar: a scan's tf must be stamped within this of the scan (s)
    scan_tf_tolerance_s: float = 0.1
    # Refused ICP refinements in a row before searching the whole premap again, 0 never does
    global_after_refusals: int = 3
    # Least time (s) from one match's start to the next, 0 matches back to back
    match_interval_s: float = 1.0
    # Chance (0-1) that an accepted match is in the wrong place altogether, as where places look alike
    wrong_place_chance: float = 0.1
    # After an accepted match, wait this long (s) for PremapModule's fix before matching again
    fix_wait_s: float = 5.0


class _PlacedScan(NamedTuple):
    """A scan's points in the live frame, with its stamp and where the robot was."""

    points: NDArray[np.float32]
    stamp: float
    robot_xy: tuple[float, float]


class LidarRelocalization(Module):
    """Matches live lidar against the premap and publishes where that puts the map."""

    config: Config
    tf: In[TFMessage]
    map_source: In[String]
    map_source_request: Out[String]
    relocalization_fix: In[PoseWithCovarianceStamped]
    relocalization_estimate: Out[RelocalizationEstimate]
    # Every match attempt's fitness (0-1, the share of live points the premap explains), accepted or not
    relocalization_strength: Out[Float32]
    local_map: In[PointCloud2]
    # TODO: clean up relocalization once the ray tracer outputs a CloudUpdate message: remove the scan input and only use that
    lidar: In[PointCloud2]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._has_map_source = False
        self._map_frame: str | None = None
        self._relocalizer: CloudRelocalizer | None = None
        # The fused fix as PremapModule last published it
        self._fix: PoseWithCovarianceStamped | None = None
        # When an estimate from here last went out (monotonic s), None before the first
        self._published_at: float | None = None
        # When live clouds went under min_local_points, None while they have enough
        self._sparse_since: float | None = None
        self._sparse_warned = False
        self.live = LiveMap(self.config.live_voxel_m)
        # Fires whenever the kept live map grows, the continuous match's cue
        self._live_changed: Subject[None] = Subject()
        self._center: tuple[float, float] | None = None
        # Stamp of the newest cloud in the kept live map
        self._live_stamp = 0.0
        # lidar_live_map: scans placed since the last fold, and the frames that have joined the live map since the last attempt
        self._scans: list[_PlacedScan] = []
        self._frames_since_attempt: set[str] = set()
        # when each listed frame last added a scan (monotonic s), counted from the module's start for a frame never heard
        self._started_s = time.monotonic()
        self._frame_seen_s: dict[str, float] = {}
        self._sweeps_since_attempt = 0
        self._refusals = 0
        self._lock = threading.Lock()

    @rpc
    def start(self) -> None:
        super().start()
        # Built now, so tf sent before the first cloud is already buffered
        self.tfbuffer  # noqa: B018
        self.register_disposable(
            ask_for_map_source(self.map_source_request, lambda: self._has_map_source)
        )

    async def handle_map_source(self, source: String) -> None:
        """Load the premap from the path *source* holds, the first time it arrives."""
        if self._has_map_source:
            return
        self._has_map_source = True
        if not source.data:
            logger.info("relocalize lidar: off, no map is in use")
            return
        premap = load_premap(source.data)
        self._map_frame = premap.frame_id
        # Premap preprocessing is the dominant cost, paid once here.
        self._relocalizer = CloudRelocalizer(premap.pointcloud, self.config.relocalize)
        logger.info("relocalize lidar: premap loaded", n_pts=len(premap))
        self._start_matching()

    async def handle_relocalization_fix(self, fix: PoseWithCovarianceStamped) -> None:
        self._fix = fix

    def _start_matching(self) -> None:
        self.register_disposable(
            self._clouds()
            .pipe(
                ops.filter(lambda _: not (self._fix is not None and self.config.relocalize_once)),
                ops.do_action(self._log_point_count_change),
                ops.filter(self._has_enough_points),
                at_most_every(self.config.match_interval_s),
            )
            .subscribe(self._relocalize)
        )

    @property
    def _awaiting_fix(self) -> bool:
        """An estimate from here went out and PremapModule's fix is still due. It stops being due after fix_wait_s."""
        return (
            self._fix is None
            and self._published_at is not None
            and time.monotonic() - self._published_at < self.config.fix_wait_s
        )

    def _clouds(self) -> Observable[PointCloud2]:
        """The live cloud to match, on one worker: each attempt takes the latest cloud the moment the last one ends, those between are dropped."""
        scans = self.lidar.observable()
        local_maps = self.local_map.observable()
        if self.config.relocalize_once:
            if self.config.live_cloud == "lidar":
                return window(scans, self.config.relocalize)
            return backpressure(local_maps)
        if self.config.live_cloud == "lidar" and not self.config.lidar_live_map:
            placed = scans.pipe(
                ops.map(self._place_scan), ops.filter(lambda scan: scan is not None)
            )
            return window(cast("Observable[PointCloud2]", placed), self.config.relocalize)
        if self.config.live_cloud == "lidar":
            # Scans placed during a fold go in the next one
            self.register_disposable(
                backpressure(scans.pipe(ops.filter(self._on_scan))).subscribe(
                    lambda _: self._keep_scans()
                )
            )
        else:
            # A local map is the whole window around the robot, so the latest replaces any waiting during a fold
            self.register_disposable(backpressure(local_maps).subscribe(self._on_local_map))
        return backpressure(self._live_changed).pipe(ops.map(lambda _: self._live_cloud()))

    def _live_cloud(self) -> PointCloud2:
        """The kept live map near the robot, stamped with the newest cloud in it."""
        with self._lock:
            cloud = self.live.cloud(
                self.config.live_frame, self._center, self.config.match_radius_m
            )
            cloud.ts = self._live_stamp
        return cloud

    def _scan_to_live(self, scan: PointCloud2) -> Transform | None:
        """The tf from *scan*'s frame to the live frame at its stamp, None (with a warning) when there is none."""
        to_live = self.tfbuffer.get(
            self.config.live_frame, scan.frame_id, scan.ts, self.config.scan_tf_tolerance_s
        )
        if to_live is None:
            logger.warning(
                f"scan skipped: no transform from {scan.frame_id!r} to {self.config.live_frame!r} at its stamp"
            )
        return to_live

    def _place_scan(self, scan: PointCloud2) -> PointCloud2 | None:
        """*scan* in the live frame, None when it has no tf at its stamp."""
        to_live = self._scan_to_live(scan)
        if to_live is None:
            return None
        points = moved(scan.points_f32().reshape(-1, 3), to_live)
        return PointCloud2.from_numpy(points, frame_id=self.config.live_frame, timestamp=scan.ts)

    def _on_scan(self, scan: PointCloud2) -> bool:
        """lidar_live_map: place *scan* in the live frame for the next fold. False when it has no tf at its stamp."""
        to_live = self._scan_to_live(scan)
        if to_live is None:
            return False
        placed = _PlacedScan(
            moved(scan.points_f32().reshape(-1, 3), to_live),
            scan.ts,
            (float(to_live.translation.x), float(to_live.translation.y)),
        )
        with self._lock:
            self._scans.append(placed)
            self._frames_since_attempt.add(scan.frame_id)
            self._frame_seen_s[scan.frame_id] = time.monotonic()
        return True

    def _keep_scans(self) -> None:
        with self._lock:
            scans, self._scans = self._scans, []
            now = time.monotonic()
            silent = {
                frame
                for frame in self.config.attempt_after_frames
                if now - self._frame_seen_s.get(frame, self._started_s)
                > self.config.silent_frame_after_s
            }
            complete = set(self.config.attempt_after_frames) <= (
                self._frames_since_attempt | silent
            )
            if complete:
                self._frames_since_attempt = set()
                self._sweeps_since_attempt += 1
                complete = self._sweeps_since_attempt >= self.config.attempt_every_sweeps
                if complete:
                    self._sweeps_since_attempt = 0
            if scans:
                self.live.add(np.concatenate([scan.points for scan in scans]))
                newest = max(scans, key=lambda scan: scan.stamp)
                if newest.stamp >= self._live_stamp:
                    self._live_stamp, self._center = newest.stamp, newest.robot_xy
        if scans and complete:
            self._live_changed.on_next(None)

    def _on_local_map(self, cloud: PointCloud2) -> None:
        to_live = self.tfbuffer.get(self.config.live_frame, cloud.frame_id)
        if to_live is None:
            logger.warning(
                f"local_map skipped: no transform from {cloud.frame_id!r} to {self.config.live_frame!r}"
            )
            return
        center = self._center
        points = cloud.points_f32().reshape(-1, 3)
        if len(points):
            # The local map is a window around the robot, so its xy middle is close enough.
            low, high = points[:, :2].min(axis=0), points[:, :2].max(axis=0)
            middle = to_live.to_matrix() @ np.array(
                [(low[0] + high[0]) / 2, (low[1] + high[1]) / 2, 0.0, 1.0]
            )
            center = (float(middle[0]), float(middle[1]))
        with self._lock:
            self.live.fold(cloud, to_live)
            self._live_stamp, self._center = cloud.ts, center
        self._live_changed.on_next(None)

    def _log_point_count_change(self, msg: PointCloud2) -> None:
        """Log when live clouds drop under min_local_points and when they reach it again, and warn once if they stay under past the grace."""
        fields = {"n_pts": len(msg), "min_local_points": self.config.min_local_points}
        if self._has_enough_points(msg):
            if self._sparse_since is not None:
                logger.info("relocalize resumed: enough local points", **fields)
            self._sparse_since = None
            return
        now = time.monotonic()
        if self._sparse_since is None:
            self._sparse_since, self._sparse_warned = now, False
            logger.info("relocalize skipped until there are enough local points", **fields)
        elif (
            not self._sparse_warned and now - self._sparse_since >= self.config.sparse_cloud_grace_s
        ):
            self._sparse_warned = True
            logger.warning(
                f"relocalize still skipped after {self.config.sparse_cloud_grace_s:.0f}s: not enough local points",
                **fields,
            )

    def _has_enough_points(self, msg: PointCloud2) -> bool:
        matches_live_map = self.config.live_cloud == "local_map" or (
            self.config.live_cloud == "lidar"
            and self.config.lidar_live_map
            and not self.config.relocalize_once
        )
        return not matches_live_map or len(msg) >= self.config.min_local_points

    def _icp_start(self, frame: str) -> MapFix | None:
        """The fused fix as ``frame -> map``, None without a transform to *frame*."""
        assert self._fix is not None and self._map_frame is not None
        fix = read_pose(self._fix, self._map_frame)
        to_live = self.tfbuffer.get(frame, fix.transform.frame_id)
        if to_live is None:
            return None
        return reexpressed(fix, to_live)

    def _relocalize(self, msg: PointCloud2) -> None:
        assert self._relocalizer is not None and self._map_frame is not None
        t0 = time.monotonic()
        n_global = self.config.global_after_refusals
        lost = n_global > 0 and self._refusals >= n_global
        if self._awaiting_fix:
            # The next match starts from the fused fix, which is on its way
            return
        if self._fix is None and self._published_at is not None:
            logger.warning(
                "relocalize lidar: no fix came back for the last estimate, matching again",
                waited_s=self.config.fix_wait_s,
            )
            self._published_at = None
        start = None
        if not self.config.relocalize_once and not lost and self._fix is not None:
            start = self._icp_start(msg.frame_id)
            if start is None:
                logger.warning(
                    "relocalize skipped: no transform from the cloud's frame to the fix",
                    frame=msg.frame_id,
                )
                return
        try:
            attempt = self._relocalizer.attempt(
                msg.pointcloud, msg.frame_id, self._map_frame, start
            )
        except Exception:
            logger.exception("relocalize() failed")
            return
        self.relocalization_strength.publish(Float32(float(attempt.result.fitness)))
        dt = time.monotonic() - t0
        if attempt.fix is None:
            self._refusals += 1
            logger.info(
                "relocalize lidar: refused, below the fitness threshold",
                time_cost_s=round(dt, 1),
                n_pts=len(msg),
                fitness_threshold=self.config.relocalize.fitness_threshold,
            )
            if n_global > 0 and self._refusals == n_global and self._fix is not None:
                logger.warning(
                    "relocalize: refusals in a row, searching the whole premap again",
                    refusals=n_global,
                )
            return
        # After a search of the whole premap one more refusal searches again: fusion may not have taken
        # the match, and the next refinement then starts from the fix that was already refused
        self._refusals = n_global - 1 if lost else 0
        logger.info("relocalize lidar: accepted", time_cost_s=round(dt, 1), n_pts=len(msg))
        attempt.fix.transform.ts = msg.ts
        self._published_at = time.monotonic()
        self.relocalization_estimate.publish(
            RelocalizationEstimate(pose_message(attempt.fix), self.config.wrong_place_chance)
        )
