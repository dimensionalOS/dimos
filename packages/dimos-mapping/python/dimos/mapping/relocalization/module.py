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

"""Relocalization: place the live ``world`` frame inside a prior map's ``map`` frame.

Loads the premap, tells the modules that estimate where it is which map file is in use, and
fuses their ``relocalization_estimate`` messages into the one fix on tf. An estimate is the
map's pose in any tf frame with a covariance (``fusion.py``). ``modules/lidar_relocalization.py`` and
``modules/fiducial_relocalization.py`` publish them, each loading what it needs from the map file.
Named locations live in the ``map`` frame, and ``named_locations`` carries the whole list both ways
(last writer wins). They persist only in the map file, so edits made without a recording are lost.
"""

from __future__ import annotations

import math
from pathlib import Path
import threading
import time
from typing import Any
import uuid

import numpy as np
import reactivex as rx
from reactivex import Subject, operators as ops
from reactivex.scheduler import EventLoopScheduler

from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import IO, In, Out
from dimos.mapping.relocalization.fusion import (
    Estimate,
    EstimateFusion,
    FusionConfig,
    MapFix,
    Outcome,
    RelocalizationEstimate,
    Vector,
    pose_message,
    read_pose,
    reexpressed,
    usable,
)
from dimos.mapping.relocalization.utils import (
    DEFAULT_MAP_FRAME,
    ResolvedMap,
    blend,
    load_locations,
    load_premap,
    resolve_map,
    yaw_deg,
)
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.PoseWithCovarianceStamped import PoseWithCovarianceStamped
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.msgs.std_msgs.String import String
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.msgs.visualization_msgs.InteractiveMarkerUpdate import (
    InteractiveMarkerUpdate,
    named_pose,
    pose_of,
)
from dimos.utils.data import resolve_named_path
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


def _stamped(tf: Transform, ts: float) -> Transform:
    return Transform(
        translation=tf.translation,
        rotation=tf.rotation,
        frame_id=tf.frame_id,
        child_frame_id=tf.child_frame_id,
        ts=ts,
    )


def _scan_stamp(scan: PointCloud2) -> float | None:
    return scan.ts


class Config(ModuleConfig):
    # Premap `.db`/`.mcap` recording; None never fixes
    map_file: str | None = None
    # Cloud to load, overriding the recording's own `map/<name>/cloud`
    cloud_stream: str | None = None
    # Live fixed frame
    world_frame: str = "world"
    # Frame for the loaded premap; None: the frame its stream names
    map_frame: str | None = None
    # The odometry frame when it is a child of world_frame, one this module moves (world -> live_frame) with each
    # fix so the placed premap stays put. None: world_frame is itself the odometry frame, and fixes move the premap
    live_frame: str | None = None
    # No map_file: this run's world frame is the map
    new_map: bool = False
    # The robot's frame, where odometry drift loosens the fix
    body_frame: str = "base_link"
    # An estimate given in a frame that moves needs a tf stamped within this of it (s)
    estimate_tf_tolerance_s: float = 0.1
    # Time constant (s) for easing a fused estimate into the fix, 0 applies it at once
    fix_smoothing_s: float = 2.0
    fusion: FusionConfig = FusionConfig()


class PremapModule(Module):
    """Loads the premap, keeps its named locations, and places it in the live world frame.

    The first fix places the premap in the ray tracer. Every later estimate is fused into the
    fix, which with a ``live_frame`` only moves ``world -> live_frame``.
    world_frame must be the frame the ray tracer maps in.
    """

    config: Config
    tf: IO[TFMessage]
    loaded_map: Out[PointCloud2]
    # The path of the map file in use, empty when there is none, at start and on every map_source_request
    map_source: Out[String]
    map_source_request: In[String]
    # Every source's estimates: the map's pose in any tf frame, its covariance, and its chance of the wrong place
    relocalization_estimate: In[RelocalizationEstimate]
    # The fix as the map's pose in the live frame, with the fused covariance
    relocalization_fix: Out[PoseWithCovarianceStamped]
    named_locations: IO[InteractiveMarkerUpdate]
    named_locations_request: In[String]
    lidar: In[PointCloud2]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self.fixes: Subject[Transform] = Subject()
        self.premap: PointCloud2 | None = None
        # Known once start() has read the map file, or found there is none
        self.source: String | None = None
        # The last accepted world_frame -> map fix; split, where the first one placed the premap for good
        self.fix: Transform | None = None
        # Split: the latest live -> premap fix, which world -> live follows
        self._map_fix: Transform | None = None
        self.fusion = EstimateFusion(self.config.fusion)
        self._lock = threading.Lock()
        self._locations: dict[str, PoseStamped] = {}
        self._server_id = uuid.uuid4().hex
        self._revision = 0
        # The map in use and its streams, once the map file has been read
        self._resolved: ResolvedMap | None = None
        # Stamp of the estimate the fix last moved for
        self._fix_ts: float | None = None
        self._body_frame_missing = False

    @rpc
    def start(self) -> None:
        super().start()
        if self.config.map_file:
            self._resolve_map(self.config.map_file)
        if self._split and self.map_frame == self._live_frame:
            raise ValueError(
                f"map_frame {self.map_frame!r} is also live_frame: the premap needs a frame of its own, "
                "since world -> live_frame moves with every fix"
            )
        self._start_tf()
        self.open_locations()
        # Clients connected before start() would otherwise never hear the list
        self.named_locations.publish(self.locations_snapshot())
        if not self.config.map_file:
            self.source = String("")
            self.map_source.publish(self.source)
            if self.config.new_map:
                logger.info("Relocalization: new map, this run's world frame is the map frame")
                self.submit(self._identity(), "new map")
            else:
                logger.info("Relocalization module disabled (no map_file configured)")
            return
        self._load_premap(self.config.map_file)
        logger.info("Relocalization module started", map_file=self.config.map_file)
        self._start_fusing()
        assert self.source is not None
        self.map_source.publish(self.source)

    def _start_fusing(self) -> None:
        """Fuse every estimate, one at a time in the order they arrive."""
        # Built now, so tf is already buffered when the first estimate needs a lookup
        self.tfbuffer  # noqa: B018
        one_at_a_time = EventLoopScheduler()
        self.register_disposable(one_at_a_time)
        self.register_disposable(
            self.relocalization_estimate.pure_observable()
            .pipe(ops.observe_on(one_at_a_time))
            .subscribe(self._fuse_or_drop)
        )

    def _fuse_or_drop(self, sent: RelocalizationEstimate) -> None:
        """Fuse one estimate. One that raises is dropped, so the estimates after it are still fused."""
        try:
            self._on_estimate(sent)
        except Exception:
            logger.exception("relocalize estimate dropped: it could not be fused")

    async def handle_map_source_request(self, _: String) -> None:
        """Resend the map source, since zenoh keeps no history for late subscribers."""
        if self.source is not None:
            self.map_source.publish(self.source)

    def _on_estimate(self, sent: RelocalizationEstimate) -> None:
        msg = sent.pose
        live_to_frame = self._live_to(msg.frame_id, msg.ts)
        if live_to_frame is None:
            logger.warning(
                "estimate skipped: no transform to its frame at its stamp",
                frame=msg.frame_id,
                live_frame=self._live_frame,
            )
            return
        in_live, covariance = reexpressed(read_pose(msg, self.map_frame), live_to_frame)
        if not usable(covariance):
            logger.warning(
                "estimate skipped: its covariance is not finite and positive definite",
                frame=msg.frame_id,
            )
            return
        estimate = Estimate(msg.ts, in_live.to_matrix(), covariance, sent.wrong_place_chance)
        with self._lock:
            outcome = self.fusion.add(estimate, self._robot_position())
            fused = self.fusion.fix
        assert fused is not None
        live_to_map = Transform.from_matrix(
            fused.pose, frame_id=self._live_frame, child_frame_id=self.map_frame, ts=fused.stamp
        )
        if outcome is Outcome.REJECTED:
            logger.info(
                "relocalize estimate rejected: far from a fix no likelier to be in the wrong place",
                frame=msg.frame_id,
                wrong_place_chance=sent.wrong_place_chance,
            )
        else:
            tf = self._world_to_live() + live_to_map if self._split else live_to_map
            if outcome is Outcome.FUSED:
                tf = self._smoothed(tf, msg.ts)
            # A late estimate leaves the clock where it is, so the next one eases in no further than its own wait
            self._fix_ts = msg.ts if self._fix_ts is None else max(self._fix_ts, msg.ts)
            self.submit(tf, outcome.value)
        # The fused fix as it stands, not the eased one on tf. Sent after a rejection too, so the source learns
        # the fix it was measured against
        self.relocalization_fix.publish(pose_message(MapFix(live_to_map, fused.covariance)))

    def _live_to(self, frame: str, ts: float) -> Transform | None:
        """``live frame -> frame`` at *ts*, from our own fix for the frames it places."""
        if frame in (self._live_frame, self.config.world_frame):
            return self.frame_to(self._live_frame, frame)
        return self.tfbuffer.get(
            self._live_frame, frame, ts, self.config.estimate_tf_tolerance_s, warn=False
        )

    def _robot_position(self) -> Vector:
        """The robot in the live frame, its origin (with one warning) when tf has no body frame."""
        to_body = self.tfbuffer.get(self._live_frame, self.config.body_frame, warn=False)
        if to_body is None:
            if not self._body_frame_missing:
                logger.warning(
                    f"no transform from {self._live_frame!r} to {self.config.body_frame!r}: "
                    "odometry drift is taken at the frame's origin"
                )
            self._body_frame_missing = True
            return np.zeros(3)
        return np.asarray(to_body.translation.to_numpy(), dtype=np.float64)

    def _smoothed(self, tf: Transform, ts: float) -> Transform:
        """The current fix moved toward *tf*, further the longer since the last fix."""
        tau = self.config.fix_smoothing_s
        if tau <= 0 or self.fix is None or self._fix_ts is None:
            return tf
        return blend(self.fix, tf, 1.0 - math.exp(-max(ts - self._fix_ts, 0.0) / tau))

    def _start_tf(self) -> None:
        # Each scan carries the edges stamped with its own stamp, so the ray tracer's lookup at that stamp finds them exactly; a fix goes out at once
        self.publish_tf()
        self.register_disposable(
            rx.merge(
                self.lidar.observable().pipe(ops.map(_scan_stamp)),
                self.fixes.pipe(ops.map(lambda _: None)),
            ).subscribe(self.publish_tf)
        )

    @property
    def _split(self) -> bool:
        """Odometry is in a frame under world: fixes move world -> live_frame and leave the placed premap where it is."""
        return self._live_frame != self.config.world_frame

    @property
    def _live_frame(self) -> str:
        """The odometry frame, which no fix moves, so live clouds and sightings kept in it never go stale."""
        return self.config.live_frame or self.config.world_frame

    def _world_to_live(self) -> Transform:
        """world -> live: identity until the first fix, then whatever puts the latest live -> premap fix on the placed premap."""
        if self.fix is None or self._map_fix is None:
            return Transform(frame_id=self.config.world_frame, child_frame_id=self._live_frame)
        return self.fix + self._map_fix.inverse()

    @property
    def map_frame(self) -> str:
        return (
            self.config.map_frame
            or (self._resolved and self._resolved.map_frame)
            or DEFAULT_MAP_FRAME
        )

    def _identity(self) -> Transform:
        return Transform(frame_id=self.config.world_frame, child_frame_id=self.map_frame)

    def _resolve_map(self, map_file: str) -> None:
        from dimos.memory.cli.dataset import open_store

        path = resolve_named_path(map_file, Path(map_file).suffix)
        with open_store(path, decode_metadata=True) as store:
            streams = store.list_streams()
        self._resolved = resolve_map(streams, self.config.cloud_stream)
        self.source = String(str(path.absolute()))
        logger.info(
            "map chosen",
            stream=self._resolved.cloud_stream,
            map_frame=self.map_frame,
            locations_stream=self._resolved.locations_stream,
        )

    def _load_premap(self, map_file: str) -> None:
        assert self._resolved is not None, "_resolve_map runs before this"
        premap = load_premap(map_file, self._resolved.cloud_stream)

        premap.frame_id = self.map_frame
        self.premap = premap

        # Only the first fix places the premap, once: split, later ones move world -> live instead.
        self.register_disposable(
            self.fixes.pipe(ops.take(1)).subscribe(lambda _: self.loaded_map.publish(premap))
        )

    def publish_tf(self, ts: float | None = None) -> None:
        """Split: world -> live always, world -> premap once placed. Otherwise world -> premap once fixed. Stamped *ts*, or now."""
        stamp = time.time() if ts is None else ts
        if self._split:
            edges = [self._world_to_live()] + ([self.fix] if self.fix is not None else [])
            self.tf.publish(TFMessage(*(_stamped(edge, stamp) for edge in edges)))
        elif self.fix is not None:
            self.tf.publish(TFMessage(_stamped(self.fix, stamp)))

    def submit(self, tf: Transform, source: str = "") -> None:
        """Publish a ``world_frame -> map`` fix the implementation already decided to believe."""
        world, map_frame = self.config.world_frame, self.map_frame
        assert (tf.frame_id, tf.child_frame_id) == (world, map_frame), (
            f"relocalize {source}: expected {world!r} -> {map_frame!r}, "
            f"got {tf.frame_id!r} -> {tf.child_frame_id!r}"
        )
        logger.info(
            "relocalize fix",
            source=source,
            world=world,
            map_frame=map_frame,
            translation=str(tf.translation),
            yaw_deg=round(yaw_deg(tf), 1),
        )
        if self._split:
            # tf is world -> premap under the current world -> live, so keep its live -> premap part
            self._map_fix = self._world_to_live().inverse() + tf
            if self.fix is None:
                self.fix = tf
        else:
            self.fix = tf
        self.fixes.on_next(tf)

    def open_locations(self) -> None:
        if self.config.map_file:
            source = str(
                resolve_named_path(self.config.map_file, Path(self.config.map_file).suffix)
            )
            assert self._resolved is not None, "_resolve_map runs before this"
            self._locations = load_locations(source, self._resolved.locations_stream)
            # Locations are in premap coordinates whatever frame their writer named
            for pose in self._locations.values():
                pose.frame_id = self.map_frame
            logger.info(
                f"Loaded {len(self._locations)} named locations from {source}: {list(self._locations)}"
            )

    async def handle_named_locations(self, published: InteractiveMarkerUpdate) -> None:
        locations: dict[str, PoseStamped] = {}
        for named in published.poses:
            pose = self.reexpress(pose_of(named), self.map_frame)
            if pose is None:
                # The publisher waits on an echo
                logger.warning(
                    f"named locations ignored: no transform from {named.header.frame_id!r} to {self.map_frame!r}"
                )
                self.named_locations.publish(self.locations_snapshot())
                return
            locations[named.name] = pose
        with self._lock:
            # An echo of our own list is a no-op
            if locations == self._locations:
                return
            self._locations = locations
            self._revision += 1
        logger.info(f"named locations: {list(locations)}")
        self.named_locations.publish(self.locations_snapshot())

    async def handle_named_locations_request(self, _: String) -> None:
        """Resend the list; zenoh keeps no history for late subscribers."""
        self.named_locations.publish(self.locations_snapshot())

    def frame_to(self, frame: str, child: str) -> Transform | None:
        """``frame -> child``, preferring our own fix over tf for world/map."""
        world, map_frame = self.config.world_frame, self.map_frame
        if frame == child:
            return Transform(frame_id=frame, child_frame_id=child)
        if self.fix is not None and (frame, child) == (world, map_frame):
            return self.fix
        if self.fix is not None and (frame, child) == (map_frame, world):
            return self.fix.inverse()
        if self._split and (frame, child) == (world, self._live_frame):
            return self._world_to_live()
        if self._split and (frame, child) == (self._live_frame, world):
            return self._world_to_live().inverse()
        return self.tfbuffer.get(frame, child)

    def reexpress(self, pose: PoseStamped, frame: str) -> PoseStamped | None:
        """*pose* in *frame*; None without a transform yet."""
        if pose.frame_id == frame:
            return pose
        frame_to_pose = self.frame_to(frame, pose.frame_id)
        if frame_to_pose is None:
            return None
        placed = frame_to_pose + Transform.from_pose("placed", pose)
        return placed.to_pose(ts=pose.ts)

    def locations_snapshot(self) -> InteractiveMarkerUpdate:
        with self._lock:
            return InteractiveMarkerUpdate(
                [named_pose(name, pose) for name, pose in self._locations.items()],
                server_id=self._server_id,
                seq_num=self._revision,
            )

    @rpc
    def location(self, name: str) -> PoseStamped:
        """The named location's pose in the map frame. Raises LookupError for an unknown name."""
        with self._lock:
            pose = self._locations.get(name)
            if pose is None:
                known = ", ".join(sorted(self._locations)) or "none"
                raise LookupError(f"no location named {name!r}, the map has: {known}")
        return pose
