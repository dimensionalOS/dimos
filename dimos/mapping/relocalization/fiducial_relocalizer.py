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

"""Placing the live frame in a map of fiducial tags.

One track of sightings per tag, a cross-check of the tracks against the tag map, then one
x, y, z, yaw solve. Pure computation; ``module.py`` is the runtime.

    relocalizer = FiducialRelocalizer(tag_map, FiducialConfig())
    relocalizer.add(sighting)
    live_to_map = relocalizer.solve()  # live -> map, or None
"""

from __future__ import annotations

from collections import deque
import math
import threading
from typing import NamedTuple

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.distance import pdist
from scipy.spatial.transform import Rotation

from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.protocol.service.spec import BaseConfig

# A track's weight in the solve stops growing once its position spread is under this (m)
_SPREAD_FLOOR_M = 0.005


class FiducialConfig(BaseConfig):
    # Sightings taken while the camera turns faster than this (deg/s) are dropped
    max_turn_rate_deg_s: float = 20.0
    # Only sightings within this range (m) count toward a tag's orientation
    orientation_range_m: float = 3.0
    # A detection's tf must be stamped within this of the detection (s)
    tf_tolerance_s: float = 0.05
    # Seconds of sightings a track keeps
    track_window_s: float = 2.0
    # Fewest sightings that make a track usable
    min_sightings: int = 15
    # A usable track's median distance (m) from its median position is at most this
    max_position_spread_m: float = 0.05
    # A track's orientation is the one held within this (deg) ...
    orientation_tolerance_deg: float = 10.0
    # ... by at least this share of its sightings
    orientation_share: float = 0.6
    # Distances between tags must match the tag map within this (m)
    pair_tolerance_m: float = 0.10
    # Robust loss scale (m) of the solve
    loss_scale_m: float = 0.05
    # Position error (m) one radian of tag orientation error counts as, small so positions lead
    yaw_weight_m: float = 0.2
    # Lidar matching is skipped for this long (s) after a tag estimate
    tag_hold_s: float = 2.0


class Sighting(NamedTuple):
    """One detection of a tag, placed in the live frame."""

    stamp: float
    tag_id: str
    live_to_tag: Transform
    range_m: float
    turn_rate_deg_s: float


class _Track(NamedTuple):
    tag_id: str
    position: np.ndarray
    spread: float
    # The live -> map yaw the tag's orientation gives, nan without a dominant orientation
    yaw: float


def _rz(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def dominant_rotation(quats: np.ndarray, tolerance_deg: float, share: float) -> Rotation | None:
    """Mean of the rotations around the one with the most others near it, None when too few are."""
    near = np.abs(quats @ quats.T) >= math.cos(math.radians(tolerance_deg) / 2.0)
    cluster = near[near.sum(axis=1).argmax()]
    if cluster.sum() < share * len(quats):
        return None
    return Rotation.from_quat(quats[cluster]).mean()


def fit(mapped: np.ndarray, live: np.ndarray) -> tuple[float, np.ndarray]:
    """The yaw and translation that best put the map points on the live ones."""
    map_mid, live_mid = mapped.mean(axis=0), live.mean(axis=0)
    a, b = mapped - map_mid, live - live_mid
    yaw = math.atan2(
        float(np.sum(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0])),
        float(np.sum(a[:, 0] * b[:, 0] + a[:, 1] * b[:, 1])),
    )
    return yaw, live_mid - _rz(yaw) @ map_mid


def _fit_error(mapped: np.ndarray, live: np.ndarray) -> float:
    yaw, translation = fit(mapped, live)
    return float(np.linalg.norm(mapped @ _rz(yaw).T + translation - live))


def consistent(mapped: np.ndarray, live: np.ndarray, tolerance: float) -> list[int]:
    """Indices of the tags whose distances to each other match the map.

    While a pair disagrees, the tag whose removal leaves the best fit is dropped. Two tags that disagree leave none.
    """
    keep = list(range(len(live)))
    while len(keep) > 1 and np.abs(pdist(mapped[keep]) - pdist(live[keep])).max() > tolerance:
        if len(keep) == 2:
            return []
        keep = min(
            ([i for i in keep if i != left_out] for left_out in keep),
            key=lambda rest: _fit_error(mapped[rest], live[rest]),
        )
    return keep


def solve_pose(
    mapped: np.ndarray,
    live: np.ndarray,
    yaws: np.ndarray,
    weights: np.ndarray,
    config: FiducialConfig,
) -> tuple[float, np.ndarray] | None:
    """Robust x, y, z, yaw fit of the map points to the live ones, None when yaw has nothing to hold it.

    *yaws* is each tag's own estimate of the yaw, nan where it has none.
    """
    known = ~np.isnan(yaws)
    if len(live) > 1:
        yaw, translation = fit(mapped, live)
    elif known[0]:
        yaw = float(yaws[0])
        translation = live[0] - _rz(yaw) @ mapped[0]
    else:
        return None

    def residuals(x: np.ndarray) -> np.ndarray:
        off = (mapped @ _rz(x[3]).T + x[:3] - live) * weights[:, None]
        turn = yaws[known] - x[3]
        turn = np.arctan2(np.sin(turn), np.cos(turn)) * weights[known] * config.yaw_weight_m
        return np.concatenate([off.ravel(), turn])

    found = least_squares(
        residuals, [*translation, yaw], loss="soft_l1", f_scale=config.loss_scale_m
    )
    return float(found.x[3]), found.x[:3]


class FiducialRelocalizer:
    """Tracks sightings of the tags in a tag map and solves for where the map is in the live frame."""

    def __init__(self, tag_map: dict[str, Transform], config: FiducialConfig) -> None:
        self.config = config
        self.tag_map = tag_map
        # Tag ids the last solve used
        self.used: list[str] = []
        self._tracks: dict[str, deque[Sighting]] = {}
        self._fresh = False
        self._lock = threading.Lock()

    def add(self, sighting: Sighting) -> None:
        """Keep *sighting* in its tag's track, unless its tag is unmapped or the camera was turning fast."""
        if sighting.tag_id not in self.tag_map:
            return
        if sighting.turn_rate_deg_s > self.config.max_turn_rate_deg_s:
            return
        with self._lock:
            track = self._tracks.setdefault(sighting.tag_id, deque())
            track.append(sighting)
            while track[0].stamp < sighting.stamp - self.config.track_window_s:
                track.popleft()
            self._fresh = True

    def solve(self) -> Transform | None:
        """``live -> map`` stamped with the newest sighting, None without new sightings or agreeing tags."""
        with self._lock:
            if not self._fresh:
                return None
            self._fresh = False
            newest = max(track[-1].stamp for track in self._tracks.values())
            oldest = newest - self.config.track_window_s
            windows = {
                tag_id: [sighting for sighting in track if sighting.stamp >= oldest]
                for tag_id, track in self._tracks.items()
            }
        tracks = [
            track
            for tag_id, sightings in windows.items()
            if (track := self._track(tag_id, sightings)) is not None
        ]
        if not tracks:
            return None
        mapped = np.array([self.tag_map[t.tag_id].translation.to_numpy() for t in tracks])
        live = np.array([t.position for t in tracks])
        keep = consistent(mapped, live, self.config.pair_tolerance_m)
        if not keep:
            return None
        spreads = np.array([tracks[i].spread for i in keep])
        solved = solve_pose(
            mapped[keep],
            live[keep],
            np.array([tracks[i].yaw for i in keep]),
            _SPREAD_FLOOR_M / np.maximum(spreads, _SPREAD_FLOOR_M),
            self.config,
        )
        if solved is None:
            return None
        yaw, translation = solved
        self.used = [tracks[i].tag_id for i in keep]
        seen = windows[self.used[0]][0].live_to_tag
        return Transform(
            translation=Vector3(translation),
            rotation=Quaternion.from_euler(Vector3(0.0, 0.0, yaw)),
            frame_id=seen.frame_id,
            child_frame_id=self.tag_map[self.used[0]].frame_id,
            ts=newest,
        )

    def _track(self, tag_id: str, sightings: list[Sighting]) -> _Track | None:
        """The tag's place in the live frame, None when it has too few sightings or they are too spread."""
        cfg = self.config
        if len(sightings) < cfg.min_sightings:
            return None
        positions = np.array([s.live_to_tag.translation.to_numpy() for s in sightings])
        position = np.median(positions, axis=0)
        spread = float(np.median(np.linalg.norm(positions - position, axis=1)))
        if spread > cfg.max_position_spread_m:
            return None
        yaw = math.nan
        quats = np.array(
            [
                s.live_to_tag.rotation.to_numpy()
                for s in sightings
                if s.range_m <= cfg.orientation_range_m
            ]
        )
        if len(quats) >= cfg.min_sightings:
            rotation = dominant_rotation(
                quats, cfg.orientation_tolerance_deg, cfg.orientation_share
            )
            if rotation is not None:
                map_to_tag = Rotation.from_quat(self.tag_map[tag_id].rotation.to_numpy())
                live_to_map = (rotation * map_to_tag.inv()).as_matrix()
                yaw = math.atan2(live_to_map[1, 0], live_to_map[0, 0])
        return _Track(tag_id, position, spread, yaw)
