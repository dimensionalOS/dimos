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
solve of the full pose. Pure computation, with ``modules/fiducial_relocalization.py`` as the runtime.

    relocalizer = FiducialRelocalizer(tag_map, FiducialConfig())
    relocalizer.add(sighting)
    solved = relocalizer.solve()  # live -> map with its covariance and the tags used, or None

``build_tag_map`` makes the tag map from sightings placed in the map frame.
"""

from __future__ import annotations

from collections import deque
from collections.abc import Iterable, Sequence
import math
import threading
from typing import NamedTuple

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.distance import pdist
from scipy.spatial.transform import Rotation

from dimos.mapping.relocalization.fusion import MapFix, Matrix, Vector
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.protocol.service.spec import BaseConfig


class FiducialConfig(BaseConfig):
    # Sightings taken while the camera turns faster than this (deg/s) are dropped
    max_turn_rate_deg_s: float = 20.0
    # Only sightings within this range (m) count toward a tag's orientation
    orientation_range_m: float = 1.9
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
    # Most sightings tried as the middle of the dominant orientation, so the cost stays linear in sightings
    max_orientation_centers: int = 512
    # Distances between tags must match the tag map within this (m)
    pair_tolerance_m: float = 0.10
    # Robust loss scale (m) of the solve
    loss_scale_m: float = 0.05
    # Position error (m) one radian of tag orientation error counts as, small so positions lead
    orientation_weight_m: float = 0.2
    # Sigma (m) of a tracked tag's position against the tag map
    position_sigma_m: float = 0.03
    # A track's weight in the solve stops growing once its position spread is under this (m)
    spread_floor_m: float = 0.005
    # Without tag orientations, the tags' RMS distance off one line must be this many position_sigma_m to solve the rotation
    off_line_sigmas: float = 3.0
    # Sigma (deg) of a tracked tag's own orientation, about each axis
    orientation_sigma_deg: float = 2.0


class Sighting(NamedTuple):
    """One detection of a tag, placed in the live frame."""

    stamp: float
    tag_id: str
    live_to_tag: Transform
    range_m: float
    turn_rate_deg_s: float


class TagTrack(NamedTuple):
    """Where one tag's sightings put it, in their frame."""

    position: Vector
    # Median distance of the sightings from that position
    spread: float
    # None without a dominant orientation
    rotation: Rotation | None


class SolvedPose(NamedTuple):
    """The ``live -> map`` fix from one solve, and the tags it came from."""

    fix: MapFix
    used: list[str]


def dominant_rotation(
    quats: Matrix, tolerance_deg: float, share: float, max_centers: int
) -> Rotation | None:
    """Mean of the rotations around the one with the most others near it, None when too few are."""
    centers = np.linspace(0, len(quats) - 1, min(len(quats), max_centers)).astype(int)
    alike = quats @ quats[centers].T
    near = np.abs(alike, out=alike) >= math.cos(math.radians(tolerance_deg) / 2.0)
    cluster = near[:, near.sum(axis=0).argmax()]
    if cluster.sum() < share * len(quats):
        return None
    return Rotation.from_quat(quats[cluster]).mean()


def track(sightings: Sequence[Sighting], config: FiducialConfig) -> TagTrack | None:
    """The tag's median position and dominant orientation, None when the sightings are too few or too spread."""
    if len(sightings) < config.min_sightings:
        return None
    positions = np.array([sighting.live_to_tag.translation.to_numpy() for sighting in sightings])
    position = np.median(positions, axis=0)
    spread = float(np.median(np.linalg.norm(positions - position, axis=1)))
    if spread > config.max_position_spread_m:
        return None
    quats = np.array(
        [
            sighting.live_to_tag.rotation.to_numpy()
            for sighting in sightings
            if sighting.range_m <= config.orientation_range_m
        ]
    )
    rotation = None
    if len(quats) >= config.min_sightings:
        rotation = dominant_rotation(
            quats,
            config.orientation_tolerance_deg,
            config.orientation_share,
            config.max_orientation_centers,
        )
    return TagTrack(position, spread, rotation)


def build_tag_map(sightings: Iterable[Sighting], config: FiducialConfig) -> dict[str, Transform]:
    """Each tag's pose in the frame its sightings are placed in, from every sighting of it.

    A tag is left out when its sightings are too few or too spread, or hold no dominant orientation.
    """
    by_tag: dict[str, list[Sighting]] = {}
    for sighting in sightings:
        if sighting.turn_rate_deg_s <= config.max_turn_rate_deg_s:
            by_tag.setdefault(sighting.tag_id, []).append(sighting)
    tag_map: dict[str, Transform] = {}
    for tag_id, seen in by_tag.items():
        found = track(seen, config)
        if found is None or found.rotation is None:
            continue
        tag_map[tag_id] = Transform(
            translation=Vector3(found.position),
            rotation=Quaternion(*found.rotation.as_quat()),
            frame_id=seen[0].live_to_tag.frame_id,
            child_frame_id=tag_id,
        )
    return tag_map


def fit(mapped: Matrix, live: Matrix) -> Matrix:
    """The 4x4 pose that best puts the map points on the live ones."""
    map_mid, live_mid = mapped.mean(axis=0), live.mean(axis=0)
    left, _, right = np.linalg.svd((live - live_mid).T @ (mapped - map_mid))
    pose = np.eye(4)
    pose[:3, :3] = left @ np.diag([1.0, 1.0, np.linalg.det(left @ right)]) @ right
    pose[:3, 3] = live_mid - pose[:3, :3] @ map_mid
    return pose


def _fit_error(mapped: Matrix, live: Matrix) -> float:
    pose = fit(mapped, live)
    return float(np.linalg.norm(mapped @ pose[:3, :3].T + pose[:3, 3] - live))


def consistent_tags(mapped: Matrix, live: Matrix, tolerance: float) -> list[int]:
    """Indices of the tags whose distances to each other match the map. Two tags that disagree leave none."""
    keep = list(range(len(live)))
    while len(keep) > 1 and np.abs(pdist(mapped[keep]) - pdist(live[keep])).max() > tolerance:
        if len(keep) == 2:
            return []
        keep = min(
            ([index for index in keep if index != left_out] for left_out in keep),
            key=lambda rest: _fit_error(mapped[rest], live[rest]),
        )
    return keep


def positions_hold_rotation(mapped: Matrix, config: FiducialConfig) -> bool:
    """Whether the tags' positions alone fix the rotation: three or more, further off one line than their noise."""
    if len(mapped) < 3:
        return False
    off_line_rms = np.linalg.svd(mapped - mapped.mean(axis=0), compute_uv=False)[1] / math.sqrt(
        len(mapped)
    )
    return bool(off_line_rms > config.off_line_sigmas * config.position_sigma_m)


def solve_pose(
    mapped: Matrix,
    live: Matrix,
    rotations: Sequence[Rotation | None],
    weights: Vector,
    config: FiducialConfig,
) -> Matrix | None:
    """Robust fit of the map points to the live ones as a 4x4 pose, None when the tags do not hold the rotation.

    *rotations* is each tag's own estimate of the rotation, None where it has none.
    """
    known = [index for index, rotation in enumerate(rotations) if rotation is not None]
    measured = [rotation for rotation in rotations if rotation is not None]
    if measured:
        start = Rotation.concatenate(measured).mean()
        translation = live.mean(axis=0) - start.apply(mapped.mean(axis=0))
    elif positions_hold_rotation(mapped, config):
        fitted = fit(mapped, live)
        start, translation = Rotation.from_matrix(fitted[:3, :3]), fitted[:3, 3]
    else:
        return None

    def residuals(motion: Vector) -> Vector:
        rotation = Rotation.from_rotvec(motion[3:]) * start
        off = (rotation.apply(mapped) + motion[:3] - live) * weights[:, None]
        turns = [
            (rotation * measured_rotation.inv()).as_rotvec()
            * weights[index]
            * config.orientation_weight_m
            for index, measured_rotation in zip(known, measured, strict=True)
        ]
        return np.concatenate([off.ravel(), *turns])

    found = least_squares(
        residuals, [*translation, 0.0, 0.0, 0.0], loss="soft_l1", f_scale=config.loss_scale_m
    )
    pose = np.eye(4)
    pose[:3, :3] = (Rotation.from_rotvec(found.x[3:]) * start).as_matrix()
    pose[:3, 3] = found.x[:3]
    return pose


def solve_covariance(
    live: Matrix, spreads: Vector, oriented_tags: int, config: FiducialConfig
) -> Matrix:
    """Covariance of the solved pose: a turn about the live frame's origin, then a shift."""
    information = np.zeros((6, 6))
    for (pos_x, pos_y, pos_z), spread in zip(live, spreads, strict=True):
        lever = [[0.0, pos_z, -pos_y], [-pos_z, 0.0, pos_x], [pos_y, -pos_x, 0.0]]
        rows = np.column_stack([np.eye(3), lever])
        information += rows.T @ rows / (config.position_sigma_m**2 + spread**2)
    information[3:, 3:] += (
        np.eye(3) * oriented_tags / math.radians(config.orientation_sigma_deg) ** 2
    )
    covariance: Matrix = np.linalg.inv(information).astype(np.float64)
    return covariance


class FiducialRelocalizer:
    """Tracks sightings of the tags in a tag map and solves for where the map is in the live frame."""

    def __init__(self, tag_map: dict[str, Transform], config: FiducialConfig) -> None:
        self.config = config
        self.tag_map = tag_map
        self._sightings: dict[str, deque[Sighting]] = {}
        self._fresh = False
        self._lock = threading.Lock()

    def add(self, sighting: Sighting) -> None:
        """Keep *sighting* in its tag's track, unless its tag is unmapped, its pose is not finite or the camera was turning fast."""
        if sighting.tag_id not in self.tag_map:
            return
        pose = sighting.live_to_tag
        if not np.isfinite([*pose.translation.to_numpy(), *pose.rotation.to_numpy()]).all():
            return
        if sighting.turn_rate_deg_s > self.config.max_turn_rate_deg_s:
            return
        with self._lock:
            kept = self._sightings.setdefault(sighting.tag_id, deque())
            kept.append(sighting)
            while kept[0].stamp < sighting.stamp - self.config.track_window_s:
                kept.popleft()
            self._fresh = True

    def solve(self) -> SolvedPose | None:
        """``live -> map`` stamped with the newest sighting, None without new sightings or agreeing tags."""
        with self._lock:
            if not self._fresh:
                return None
            self._fresh = False
            newest = max(kept[-1].stamp for kept in self._sightings.values())
            oldest = newest - self.config.track_window_s
            windows = {
                tag_id: [sighting for sighting in kept if sighting.stamp >= oldest]
                for tag_id, kept in self._sightings.items()
            }
        tracks = {
            tag_id: found
            for tag_id, sightings in windows.items()
            if (found := track(sightings, self.config)) is not None
        }
        if not tracks:
            return None
        tag_ids = list(tracks)
        mapped = np.array([self.tag_map[tag_id].translation.to_numpy() for tag_id in tag_ids])
        live = np.array([tracks[tag_id].position for tag_id in tag_ids])
        keep = consistent_tags(mapped, live, self.config.pair_tolerance_m)
        if not keep:
            return None
        used = [tag_ids[index] for index in keep]
        spreads = np.array([tracks[tag_id].spread for tag_id in used])
        rotations = [self._rotation(tag_id, tracks[tag_id].rotation) for tag_id in used]
        floor = self.config.spread_floor_m
        weights = floor / np.maximum(spreads, floor)
        solved = solve_pose(mapped[keep], live[keep], rotations, weights, self.config)
        if solved is None:
            return None
        live_to_map = Transform.from_matrix(
            solved,
            frame_id=windows[used[0]][0].live_to_tag.frame_id,
            child_frame_id=self.tag_map[used[0]].frame_id,
            ts=newest,
        )
        oriented_tags = sum(rotation is not None for rotation in rotations)
        covariance = solve_covariance(live[keep], spreads, oriented_tags, self.config)
        return SolvedPose(MapFix(live_to_map, covariance), used)

    def _rotation(self, tag_id: str, rotation: Rotation | None) -> Rotation | None:
        """The ``live -> map`` rotation a tag's orientation in the live frame gives, None without one."""
        if rotation is None:
            return None
        return rotation * Rotation.from_quat(self.tag_map[tag_id].rotation.to_numpy()).inv()
