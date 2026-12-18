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

"""Placing a live point cloud (lidar scans or a local map) into a prior map.

Coarse FPFH+RANSAC to find the place, then point-to-plane ICP over narrowing
distances to settle it. Pure computation, with ``lidar_module.py`` as the runtime
and ``tune.py`` to measure it.

    relocalizer = CloudRelocalizer(premap_cloud, PRESETS["mid360"])
    tf = relocalizer.relocalize(live_cloud, "world", "map")  # world -> map, or None

Configs are per-rig :data:`PRESETS`; see tune.md to measure a new one.
"""

from __future__ import annotations

import ctypes
import functools
import math
from typing import TYPE_CHECKING, NamedTuple

import numpy as np

from dimos.mapping.relocalization.fusion import (
    MapFix,
    Matrix,
    motion_between,
    seen_from,
    transform_of,
    xyz_yaw,
    yaw_rotation,
)
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.protocol.service.spec import BaseConfig
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# Premap kept around the placed live cloud for ICP (m)
_ICP_MARGIN_M = 2.0

if TYPE_CHECKING:
    # open3d is imported lazily (heavy); these names are for signatures only.
    from open3d.geometry import PointCloud
    from open3d.pipelines.registration import Feature, RegistrationResult


class _Prepared(NamedTuple):
    """A cloud's downsampled forms and features, under one config."""

    coarse: PointCloud  # downsampled at voxel_coarse, with normals
    fpfh: Feature  # FPFH descriptors of `coarse`
    fine: PointCloud  # downsampled at voxel_fine, with normals


class _Alignment(NamedTuple):
    """A registration with the clouds its correspondences index."""

    result: RegistrationResult
    source: PointCloud
    target: PointCloud
    # Roll and pitch (deg) the registration had before they were left out
    tilt_deg: float = 0.0


def _level(placement: Matrix, about: Matrix) -> Matrix:
    """*placement* without its roll and pitch, turned about the point *about* so that point lands where it did."""
    level = np.eye(4)
    level[:3, :3] = yaw_rotation(math.atan2(placement[1, 0], placement[0, 0]))
    level[:3, 3] = placement[:3, :3] @ about + placement[:3, 3] - level[:3, :3] @ about
    return level


class RelocAttempt(NamedTuple):
    """One decided attempt: the fix if accepted, and what it was scored on."""

    fix: MapFix | None
    result: RegistrationResult


class RelocalizeConfig(BaseConfig):
    """The aligner's knobs for one rig; scale fields are required, so there is no default."""

    voxel_coarse: float  # FPFH + RANSAC scale
    voxel_fine: float  # ICP scale
    # Normal and feature neighbourhoods, in multiples of the working voxel.
    normal_radius_factor: float
    fpfh_radius_factor: float
    coarse_dist_factor: float  # RANSAC correspondence distance / voxel_coarse
    ransac_iters: int
    mutual_filter: bool
    edge_length: float
    # ICP correspondence distance / voxel_fine for the last stage; earlier stages double it
    icp_dist_factor: float
    icp_stages: int
    # Orient normals to +z so FPFH is consistent across passes; needs a shared up axis
    orient_normals: bool
    # Best-of-N RANSAC+ICP, by fitness
    ransac_restarts: int
    # ICP fitness a fix must clear to be published
    fitness_threshold: float
    # Scan window: first try at `min_frames`, hold at most `max_frames`
    min_frames: int
    max_frames: int

    # Search budgets, not rig-specific.
    normal_max_nn: int = 30
    fpfh_max_nn: int = 100
    ransac_confidence: float = 0.999
    ransac_n: int = 3  # the minimum for a rigid transform
    icp_max_iter: int = 200
    # Sigma (m) of the noise on each lidar point, for the fix's covariance
    point_noise_m: float = 0.02
    # Sigmas of the error all points of a cloud share (calibration, the premap, drift inside the cloud):
    # a shift (m) and a turn about the cloud's middle (deg)
    shared_error_m: float = 0.05
    shared_yaw_error_deg: float = 0.3
    # A refinement's covariance also takes the spread of ICP rerun from 8 starts across the start's own covariance,
    # when those starts are further off than ICP's widest stage reaches
    spread_starts: bool = True
    # OpenMP threads one align may use (Open3D's RANSAC / ICP / FPFH); 0 keeps OpenMP's default, every core
    threads: int = 0


# Livox mid360 on a Go2, outdoors; trial 229 of the go2-sf-area1 study.
MID360 = RelocalizeConfig(
    voxel_coarse=0.59,
    voxel_fine=0.30,
    normal_radius_factor=1.72,
    fpfh_radius_factor=4.13,
    coarse_dist_factor=2.73,
    ransac_iters=1_578_291,
    mutual_filter=True,
    edge_length=0.70,
    icp_dist_factor=0.55,
    icp_stages=2,
    orient_normals=True,
    ransac_restarts=1,
    fitness_threshold=0.6,
    min_frames=3,
    max_frames=7,
)

# The mid360 scales with the nav stack accept policy, from the go2 sf office replays.
MID360_NAV = MID360.model_copy(update={"fitness_threshold": 0.8, "ransac_restarts": 3})

# Rig name to its measured settings (tune.md).
PRESETS: dict[str, RelocalizeConfig] = {"mid360": MID360, "mid360-nav": MID360_NAV}
DEFAULT_PRESET = "mid360"


class CloudRelocalizer:
    """A prior map, preprocessed once under ``config``, that places live clouds into itself."""

    def __init__(self, global_map: PointCloud, config: RelocalizeConfig) -> None:
        self.config = config
        self.map = global_map
        self._target = self._prepare(global_map)

    def _prepare(self, cloud: PointCloud) -> _Prepared:
        """Downsample, estimate normals, compute FPFH under this relocalizer's config."""
        import open3d as o3d  # type: ignore[import-untyped]

        cfg = self.config
        coarse = self._normals(cloud.voxel_down_sample(cfg.voxel_coarse), cfg.voxel_coarse)
        fpfh = o3d.pipelines.registration.compute_fpfh_feature(
            coarse,
            o3d.geometry.KDTreeSearchParamHybrid(
                radius=cfg.voxel_coarse * cfg.fpfh_radius_factor, max_nn=cfg.fpfh_max_nn
            ),
        )
        return _Prepared(coarse=coarse, fpfh=fpfh, fine=self._fine(cloud))

    def _fine(self, cloud: PointCloud) -> PointCloud:
        return self._normals(
            cloud.voxel_down_sample(self.config.voxel_fine), self.config.voxel_fine
        )

    def _normals(self, pcd: PointCloud, voxel: float) -> PointCloud:
        import open3d as o3d  # type: ignore[import-untyped]

        cfg = self.config
        pcd.estimate_normals(
            o3d.geometry.KDTreeSearchParamHybrid(
                radius=voxel * cfg.normal_radius_factor, max_nn=cfg.normal_max_nn
            )
        )
        if cfg.orient_normals:
            pcd.orient_normals_to_align_with_direction([0.0, 0.0, 1.0])
        return pcd

    def _near(self, source: PointCloud, placement: np.ndarray) -> PointCloud:
        """The premap's fine cloud around *source* placed by *placement*."""
        import open3d as o3d  # type: ignore[import-untyped]

        points = np.asarray(source.points) @ placement[:3, :3].T + placement[:3, 3]
        lo, hi = points.min(axis=0) - _ICP_MARGIN_M, points.max(axis=0) + _ICP_MARGIN_M
        return self._target.fine.crop(o3d.geometry.AxisAlignedBoundingBox(lo, hi))

    def align(self, local_map: PointCloud, initial: np.ndarray | None = None) -> RegistrationResult:
        """Best registration of ``local_map`` against the prior map, however poor.

        ``.transformation`` places the live cloud in the map (map <- live). With an
        ``initial`` placement (map <- live, 4x4) only ICP runs from it, no global search.
        """
        return self._align(local_map, initial).result

    def _refine(
        self, source: PointCloud, coarse_T: Matrix, target: PointCloud | None = None
    ) -> _Alignment:
        """Point-to-plane ICP from wide to narrow, so a distant guess is still reachable.

        *target* is the premap around the source when the caller already has it.
        """
        import open3d as o3d

        cfg = self.config
        reg = o3d.pipelines.registration
        if target is None:
            target = self._near(source, coarse_T)
        result = None
        for stage in reversed(range(max(cfg.icp_stages, 1))):
            result = reg.registration_icp(
                source,
                target,
                cfg.voxel_fine * cfg.icp_dist_factor * (2**stage),
                coarse_T,
                reg.TransformationEstimationPointToPlane(),
                reg.ICPConvergenceCriteria(max_iteration=cfg.icp_max_iter),
            )
            coarse_T = result.transformation
        return _Alignment(result, source, target)

    def _leveled(self, aligned: _Alignment) -> _Alignment:
        """*aligned* without its roll and pitch, which a fix does not hold, scored again as it then lies."""
        import open3d as o3d

        cfg = self.config
        placement = np.asarray(aligned.result.transformation)
        middle = np.asarray(aligned.source.points).mean(axis=0)
        result = o3d.pipelines.registration.evaluate_registration(
            aligned.source,
            aligned.target,
            cfg.voxel_fine * cfg.icp_dist_factor,
            _level(placement, middle),
        )
        tilt_deg = math.degrees(math.acos(min(max(float(placement[2, 2]), -1.0), 1.0)))
        return _Alignment(result, aligned.source, aligned.target, tilt_deg)

    def _align(self, local_map: PointCloud, initial: Matrix | None) -> _Alignment:
        """The best registration, level: its fitness is that of the placement a fix can hold."""
        import open3d as o3d

        cfg = self.config
        reg = o3d.pipelines.registration
        _limit_openmp_threads(cfg.threads)

        if initial is not None:
            return self._leveled(self._refine(self._fine(local_map), initial))
        source = self._prepare(local_map)
        dist = cfg.voxel_coarse * cfg.coarse_dist_factor

        def hypothesis() -> RegistrationResult:
            return reg.registration_ransac_based_on_feature_matching(
                source.coarse,
                self._target.coarse,
                source.fpfh,
                self._target.fpfh,
                mutual_filter=cfg.mutual_filter,
                max_correspondence_distance=dist,
                estimation_method=reg.TransformationEstimationPointToPoint(False),
                ransac_n=cfg.ransac_n,
                checkers=[
                    reg.CorrespondenceCheckerBasedOnEdgeLength(cfg.edge_length),
                    reg.CorrespondenceCheckerBasedOnDistance(dist),
                ],
                criteria=reg.RANSACConvergenceCriteria(cfg.ransac_iters, cfg.ransac_confidence),
            )

        scored = [
            self._leveled(self._refine(source.fine, np.asarray(hypothesis().transformation)))
            for _ in range(max(cfg.ransac_restarts, 1))
        ]
        return max(scored, key=lambda aligned: aligned.result.fitness)

    def _match_covariance(self, aligned: _Alignment) -> Matrix:
        """Covariance of the map's pose in the live cloud's frame, from the matched points' normals."""
        cfg = self.config
        pairs = np.asarray(aligned.result.correspondence_set)
        placement = np.asarray(aligned.result.transformation)
        placed = np.asarray(aligned.source.points)[pairs[:, 0]] @ placement[:3, :3].T
        normals = np.asarray(aligned.target.normals)[pairs[:, 1]]
        rows = np.column_stack(
            [normals, normals[:, 1] * placed[:, 0] - normals[:, 0] * placed[:, 1]]
        )
        values, vectors = np.linalg.eigh(rows.T @ rows)
        inverse = (vectors / np.maximum(values, values.max() * 1e-9)) @ vectors.T
        held = inverse @ rows.T @ rows
        middle = placed.mean(axis=0)
        shared = seen_from(
            np.diag([cfg.shared_error_m**2] * 3 + [math.radians(cfg.shared_yaw_error_deg) ** 2]),
            np.array([middle[0], middle[1], 0.0, 0.0]),
        )
        in_map = cfg.point_noise_m**2 * inverse + held @ shared @ held.T
        to_live = np.eye(4)
        to_live[:3, :3] = yaw_rotation(-math.atan2(placement[1, 0], placement[0, 0]))
        covariance: Matrix = to_live @ in_map @ to_live.T
        return covariance

    def _start_spread(
        self, aligned: _Alignment, initial: Matrix, initial_covariance: Matrix
    ) -> Matrix:
        """Spread of the map's pose over ICP reruns from starts across *initial_covariance*, about the result.

        No reruns, and no spread, when every start moves the cloud less than the widest ICP stage reaches.
        """
        cfg = self.config
        values, vectors = np.linalg.eigh(initial_covariance)
        root = vectors * np.sqrt(np.maximum(values, 0.0) * len(values))
        motions = [sign * column for column in root.T for sign in (1.0, -1.0)]
        points = np.asarray(aligned.source.points)
        turned = np.column_stack([-points[:, 1], points[:, 0], np.zeros(len(points))])
        moved = max(
            float(np.linalg.norm(motion[:3] + motion[3] * turned, axis=1).max())
            for motion in motions
        )
        if moved <= cfg.voxel_fine * cfg.icp_dist_factor * 2 ** (max(cfg.icp_stages, 1) - 1):
            return np.zeros((4, 4))
        target = aligned.target if moved <= _ICP_MARGIN_M else None
        found = xyz_yaw(Transform.from_matrix(np.linalg.inv(aligned.result.transformation)))
        middle = points.mean(axis=0)
        spread = np.zeros((4, 4))
        for motion in motions:
            start = transform_of(motion, "", "", 0.0).to_matrix()
            rerun = self._refine(aligned.source, initial @ np.linalg.inv(start), target).result
            landed = xyz_yaw(
                Transform.from_matrix(
                    np.linalg.inv(_level(np.asarray(rerun.transformation), middle))
                )
            )
            off = motion_between(found, landed)
            spread += np.outer(off, off)
        return spread / len(motions)

    def relocalize(
        self, local_map: PointCloud, world_frame: str, map_frame: str
    ) -> Transform | None:
        """The ``world_frame -> map_frame`` transform, or ``None`` when nothing was good enough."""
        fix = self.attempt(local_map, world_frame, map_frame).fix
        return None if fix is None else fix.transform

    def attempt(
        self,
        local_map: PointCloud,
        world_frame: str,
        map_frame: str,
        initial: MapFix | None = None,
    ) -> RelocAttempt:
        """The fix if accepted, ready to publish, with its covariance and the registration it was scored on.

        With ``initial`` (a ``world_frame -> map_frame`` fix) it is refined from there instead of searched for.
        """
        start = None if initial is None else np.asarray(initial.transform.inverse().to_matrix())
        aligned = self._align(local_map, start)
        result = aligned.result
        logger.info(
            f"align: fitness={result.fitness:.3f} rmse={result.inlier_rmse:.3f} "
            f"without its {aligned.tilt_deg:.2f} deg of tilt"
        )
        if result.fitness < self.config.fitness_threshold:
            return RelocAttempt(None, result)
        covariance = self._match_covariance(aligned)
        if initial is not None and start is not None and self.config.spread_starts:
            covariance = covariance + self._start_spread(aligned, start, initial.covariance)
        placement = Transform.from_matrix(
            np.asarray(result.transformation), frame_id=map_frame, child_frame_id=world_frame
        )
        return RelocAttempt(MapFix(placement.inverse(), covariance), result)


@functools.cache
def _openmp_runtime() -> ctypes.CDLL | None:
    """The OpenMP runtime Open3D loaded into this process (libgomp / libomp), found in its memory map; None if none is."""
    try:
        with open("/proc/self/maps") as maps:
            paths = {line.split()[-1] for line in maps if "libgomp" in line or "libomp" in line}
    except OSError:
        paths = set()
    for path in sorted(paths):
        try:
            return ctypes.CDLL(path)
        except OSError:
            continue
    logger.warning("relocalize: no OpenMP runtime found, its thread count is left as is")
    return None


def _limit_openmp_threads(threads: int) -> None:
    """Cap the OpenMP team the calling thread starts (the setting is per thread, so call it from the aligning thread)."""
    if threads <= 0:
        return
    runtime = _openmp_runtime()
    if runtime is not None:
        runtime.omp_set_num_threads(threads)
