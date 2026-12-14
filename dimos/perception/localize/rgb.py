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

"""Localize on an RGB-only rig: one instant's pictures, detected, matched and lifted together.

Without depth or a lidar one frame cannot place an object, so an RGB-only rig answers from
the pictures all its cameras took at one moment (a simulator renders them at the same step).
The steps are plain functions over posed pictures, for any caller that has them:

1. :func:`detect_views`: each :class:`PosedPicture` (a picture, its camera posed when it was
   taken, and the pixels the robot's own links cover, ``LinkHulls.mask``) to every query's
   :class:`Outline`; outlines mostly blind are the robot and are dropped.
2. :func:`lift_views`: one query's outlines matched across cameras by their centre rays
   (``hull.match_views``, the overview camera first) and each object measured from its
   outlines (:func:`measure_outlines`, ``hull.measure_hull``) as a :class:`Sighted`: centre,
   size, yaw, top and bottom, box or round shape.

:class:`RgbLocalizer` runs them on a :class:`~dimos.perception.localize.rig.Rig` posed by tf:
``PerceptionLocalize`` with ``geometry=RgbLocalizeConfig(...)``.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
import hashlib
import threading
from typing import TYPE_CHECKING, Any

import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel
from scipy.ndimage import distance_transform_edt

from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2
from dimos.perception.detection.type.detection2d.imageDetections2D import ImageDetections2D
from dimos.perception.detection.type.detection2d.seg import Detection2DSeg
from dimos.perception.detection.type.detection3d.pointcloud import Detection3DPC
from dimos.perception.localize.dandetect import NoSegmenter
from dimos.perception.localize.hull import (
    MAX_BLIND_SHARE,
    HullConfig,
    HullMeasurement,
    HullView,
    match_views,
    measure_hull,
    seen_view,
)
from dimos.perception.localize.localize import detect_frame
from dimos.perception.localize.rig import TF_TOLERANCE, Rig
from dimos.perception.localize.self_mask import LinkHulls, SelfMaskConfig
from dimos.perception.localize.types import Localization, LocalizeParams
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from dimos.perception.camera_view import CameraView
    from dimos.perception.detection.type.detection2d.bbox import Detection2DBBox
    from dimos.perception.localize.dandetect import DanDetector, Detector, Segmenter

logger = setup_logger()

#: Pictures of different cameras this close in time (s) are one moment.
SYNC_TOLERANCE = 0.02


class RgbLocalizeConfig(BaseModel):
    """An RGB-only rig: objects rest on a level support, seen by several cameras at once.

    Attributes:
        support_z: World height of the surface objects rest on.
        sync_tolerance_s: Pictures of different cameras this close in time are one moment.
        tf_tolerance_s: How far from a picture's stamp tf may pose its camera; on a robot
            whose clock steps, about half a step.
        overview_camera: The optical frame of the camera that sees the whole scene, which
            outline matching starts from.
        self_mask: The robot's own links, posed by tf, whose pixels are blind; None for a
            rig that never sees itself.
    """

    support_z: float
    sync_tolerance_s: float = SYNC_TOLERANCE
    tf_tolerance_s: float = TF_TOLERANCE
    overview_camera: str | None = None
    self_mask: SelfMaskConfig | None = None


@dataclass
class PosedPicture:
    """One camera's picture with the camera posed when it took it.

    Attributes:
        image: The picture.
        camera: The camera at the picture's stamp.
        blind: Pixels that cannot judge an object behind them (the robot's own links,
            ``LinkHulls.mask``), or None.
        depth: The depth aligned to it (a depth camera's ``depth_image``), which settles a
            single view's height (``depth_top``); None without one.
    """

    image: Image
    camera: CameraView
    blind: NDArray[np.bool_] | None = None
    depth: Image | None = None


@dataclass
class Outline:
    """One instance a query found in one posed picture.

    Attributes:
        detection: What the detector found: box, score, query, and its mask if it has one.
        view: The outline as the hull judges it: its camera, its pixels less the blind ones,
            and the blind pixels.
        depth: Its picture's aligned depth, or None.
    """

    detection: Detection2DBBox
    view: HullView
    depth: Image | None = None

    @property
    def label(self) -> str:
        return self.detection.name

    @property
    def query(self) -> int:
        """The index of the query that found it."""
        return self.detection.class_id

    @property
    def score(self) -> float:
        return float(self.detection.confidence)

    @property
    def ts(self) -> float:
        return float(self.detection.ts)


@dataclass
class Sighted:
    """One object found at one moment, measured from its outlines in one or more cameras.

    Attributes:
        label: The query that found it.
        score: Its best outline's detector score.
        measurement: The RGB-only lift's measurement.
        outlines: The outlines it was measured from, one per camera. They hold the pictures
            and masks: leave them out (``dataclasses.replace(s, outlines=[])``) to send it
            to another module.
        ts: When the pictures were taken.
    """

    label: str
    score: float
    measurement: HullMeasurement
    outlines: list[Outline] = field(default_factory=list)
    ts: float = 0.0

    @property
    def instance_id(self) -> str:
        """Its label, moment and place as a short digest: the same answer names it alike."""
        x, y, z = (round(float(v), 3) for v in self.measurement.center)
        text = f"{self.label}:{self.ts:.3f}:{x}:{y}:{z}"
        return hashlib.blake2s(text.encode(), digest_size=4).hexdigest()

    def as_localization(self, world_frame: str, ambiguity_margin: float = 1.0) -> Localization:
        """As localize's answer type: its cloud is the fitted shape's corners."""
        m = self.measurement
        cloud = m.outline if len(m.outline) else m.points
        return Localization(
            instance_id=self.instance_id,
            semantic_score=self.score,
            ambiguity_margin=ambiguity_margin,
            position_world_xyz=(float(m.center[0]), float(m.center[1]), float(m.center[2])),
            frame_id=world_frame,
            first_seen_timestamp=self.ts,
            last_seen_timestamp=self.ts,
            point_cloud=PointCloud2.from_numpy(
                np.asarray(cloud, dtype=np.float32), frame_id=world_frame, timestamp=self.ts
            ),
            n_views=len(m.views_used),
        )

    def as_dict(self) -> dict[str, Any]:
        """Its measurement as plain data (metres and degrees, yaw in [-180, 180))."""
        m = self.measurement
        return {
            "id": self.instance_id,
            "label": self.label,
            "score": round(self.score, 3),
            "center": [round(float(v), 4) for v in m.center],
            "size": [round(float(v), 4) for v in m.size],
            "yaw_deg": round((float(m.yaw_deg) + 180.0) % 360.0 - 180.0, 1),
            "top_z": round(float(m.top_z), 4),
            "bottom_z": round(float(m.bottom_z), 4),
            "views": list(m.views_used),
            "single_view": m.single_view,
            "gap_mm": None if m.gap_m is None else round(1000 * m.gap_m, 1),
            "shape": m.shape,
            "diameters": None if m.diameters is None else [round(d, 4) for d in m.diameters],
            "warnings": list(m.warnings),
            "height_from": m.height_from,
            "ts": self.ts,
        }


def detection_mask(detection: Detection2DBBox) -> NDArray[np.bool_]:
    """A detection's outline in its image: its mask, or its box when it has none."""
    if isinstance(detection, Detection2DSeg):
        return np.asarray(detection.mask) > 0
    image = detection.image
    outline = np.zeros((image.height, image.width), dtype=bool)
    x1, y1, x2, y2 = (round(v) for v in detection.bbox)
    outline[max(y1, 0) : max(y2 + 1, 0), max(x1, 0) : max(x2 + 1, 0)] = True
    return outline


def synced_frames(
    rig: Rig, ts: float | None = None, tolerance: float = SYNC_TOLERANCE
) -> dict[str, Image]:
    """Each camera's picture of one moment: ``ts``, or the newest every camera has.

    A camera with no picture within ``tolerance`` of that moment is left out.
    """
    newest: dict[str, float] = {}
    for frame, camera in rig.cameras.items():
        try:
            newest[frame] = float(camera.color.last().ts)
        except LookupError:
            continue
    if not newest:
        return {}
    moment = min(newest.values()) if ts is None else ts
    frames: dict[str, Image] = {}
    for frame in newest:
        try:
            frames[frame] = rig.cameras[frame].color.at(moment, tolerance).first().load()
        except LookupError:
            continue
    return frames


def detect_views(
    pictures: Sequence[PosedPicture],
    queries: list[str],
    *,
    detector: Detector,
    threshold: float,
    segmenter: Segmenter | None = None,
    boxes: list[list[float]] | None = None,
    max_blind_share: float = MAX_BLIND_SHARE,
) -> list[Outline]:
    """Every query's outlines in every picture, best first.

    Args:
        pictures: The posed pictures, with their blind pixels.
        queries: The labels to find; an outline's ``query`` is its label's index.
        detector: Finds the instances; a ``MaskDetector`` (SAM 3) keeps its masks.
        threshold: Least detector score of an outline.
        segmenter: Turns a box detector's boxes into masks; without one a box is its outline.
        boxes: Pixel boxes around instances like the ones wanted (``MaskDetector`` only).
        max_blind_share: An outline whose pixels are more than this share blind is the
            robot and is dropped; blind pixels are taken out of the others.
    """
    outlines: list[Outline] = []
    for picture in pictures:
        found = detect_frame(
            picture.image, queries, list(range(len(queries))), detector, threshold, boxes
        )
        if not found:
            continue
        segmented = (segmenter or NoSegmenter()).segment(
            ImageDetections2D(image=picture.image, detections=found)
        )
        for detection in segmented:
            view = seen_view(
                picture.camera, detection_mask(detection), picture.blind, max_blind_share
            )
            if view is not None:
                outlines.append(Outline(detection, view, picture.depth))
    return sorted(outlines, key=lambda outline: -outline.score)


#: Fewest depth points that measure a height.
MIN_DEPTH_POINTS = 30
#: The top is this percentile of the depth points' heights (above it: noise). High, because
#: a camera that sees an object from the side sees little of its top: a mallet's knob is a
#: few percent of its pixels from the head (the 90th percentile put a 74 mm top at 50-68 mm).
DEPTH_TOP_PERCENTILE = 98.0
#: Depth points this far below the support are not on the object (m).
DEPTH_BELOW_SUPPORT_M = 0.01
#: The band of support around an outline whose depth sets the depth's scale (px from it).
SUPPORT_RING_PX = (6.0, 30.0)
#: Scales past these are not a depth source's error but something else in the ring. A
#: monocular model's metric scale can be far off (Depth Anything V2 metric indoor reads a
#: D455's table at twice its distance, and a wide wrist lens's 3.5-3.8x as far), but it is
#: the same within a few percent locally.
SUPPORT_SCALE_RANGE = (0.2, 5.0)


def support_scaled(outline: Outline, support_z: float) -> Image | None:
    """``outline``'s depth (metres), scaled so that the support around the object is at
    ``support_z``: the median ratio of the support's true depth to the measured one over a
    ring of pixels around the outline (the robot's own pixels left out). A depth camera is
    within a percent or two of true; a depth model's (``DepthEstimatorModule``) metric scale
    can be off severalfold, but holds locally, so the table around the object sets it.
    Unscaled when the ring shows too little support or a scale outside
    ``SUPPORT_SCALE_RANGE``; None without depth."""
    if outline.depth is None:
        return None
    metres = np.asarray(outline.depth.data, dtype=np.float32).reshape(outline.view.mask.shape)
    if outline.depth.data.dtype == np.uint16:
        metres = metres / 1000.0
    away = distance_transform_edt(~outline.view.mask)
    ring = (away > SUPPORT_RING_PX[0]) & (away <= SUPPORT_RING_PX[1]) & (metres > 0)
    if outline.view.blind is not None:
        ring &= ~outline.view.blind
    rows, cols = np.nonzero(ring)
    scale = 1.0
    if len(rows) >= MIN_DEPTH_POINTS:
        camera = outline.view.camera
        origin, rays = camera.pixel_rays(np.column_stack([cols, rows]).astype(float))
        with np.errstate(divide="ignore", invalid="ignore"):
            along = (support_z - origin[2]) / rays[:, 2]
            ratio = along * (rays @ camera.forward) / metres[rows, cols]
        ratio = ratio[np.isfinite(ratio) & (along > 0)]
        if len(ratio) >= MIN_DEPTH_POINTS:
            fitted = float(np.median(ratio))
            if SUPPORT_SCALE_RANGE[0] <= fitted <= SUPPORT_SCALE_RANGE[1]:
                scale = fitted
    return Image.from_numpy(
        (metres * scale).astype(np.float32),
        format=ImageFormat.DEPTH,
        frame_id=outline.depth.frame_id,
        ts=outline.depth.ts,
    )


def depth_top(outline: Outline, support_z: float) -> float | None:
    """The top of the object in ``outline``, from its picture's aligned depth scaled to the
    support around it (``support_scaled``): the outline lifted to world points as localize
    lifts a detection (``Detection3DPC.from_depth``: mask eroded, the depth cluster at its
    median), their ``DEPTH_TOP_PERCENTILE`` height. None without depth or with too few
    points on the object."""
    depth = support_scaled(outline, support_z)
    if depth is None:
        return None
    camera = outline.view.camera
    world_in_optical = Transform.from_matrix(
        np.linalg.inv(camera.world_from_optical),
        frame_id=camera.info.frame_id,
        child_frame_id="world",
    )
    lifted = Detection3DPC.from_depth(outline.detection, depth, camera.info, world_in_optical)
    if lifted is None:
        return None
    points, _ = lifted.pointcloud.as_numpy()
    heights = points[:, 2][points[:, 2] > support_z - DEPTH_BELOW_SUPPORT_M]
    if len(heights) < MIN_DEPTH_POINTS:
        return None
    return float(np.percentile(heights, DEPTH_TOP_PERCENTILE))


#: Several outlines carve an object only as far as each shows all of it: one cut short by
#: something nearer its camera (a wrist camera's own finger) shaves the carved object thin and
#: raises its top (a 74 mm mallet carved 3 mm wide and 104 mm tall). A camera's depth measures
#: the top directly, so a carved top this far from it (m, or this share of the depth's
#: height, whichever is more) is a cut-short view, and that depth measures the object alone.
CARVE_DEPTH_TOLERANCE = (0.015, 0.25)


def measure_outlines(
    outlines: Sequence[Outline],
    support_z: float,
    config: HullConfig | None = None,
    height: float | None = None,
) -> Sighted:
    """One object resting at height ``support_z``, measured from its outlines (ideally in 2-3
    cameras). One outline's height is ``height`` when given, else its depth's, else a flagged
    guess (``HullMeasurement.height_from``). Several outlines carve it, unless the largest
    one's depth contradicts the carving (``CARVE_DEPTH_TOLERANCE``): then that one measures
    it alone, with a warning.

    Raises:
        ValueError: No outline, or the outlines disagree on every point.
    """
    if not outlines:
        raise ValueError("no outline to measure")
    height_from = "given"
    if height is None and len(outlines) == 1:
        top = depth_top(outlines[0], support_z)
        if top is not None:
            height, height_from = top - support_z, "depth"
    sighted = Sighted(
        label=outlines[0].label,
        score=max(outline.score for outline in outlines),
        measurement=measure_hull(
            [outline.view for outline in outlines], support_z, config, height, height_from
        ),
        outlines=list(outlines),
        ts=max(outline.ts for outline in outlines),
    )
    if height is None and len(outlines) > 1:
        return _checked_by_depth(sighted, support_z, config)
    return sighted


def _checked_by_depth(carved: Sighted, support_z: float, config: HullConfig | None) -> Sighted:
    """``carved``, or, when the largest outline with depth puts the top elsewhere
    (``CARVE_DEPTH_TOLERANCE``), the object measured from that outline and its depth alone."""
    for outline in sorted(carved.outlines, key=lambda o: -int(o.view.mask.sum())):
        top = depth_top(outline, support_z)
        if top is not None:
            break
    else:
        return carved
    measured = top - support_z
    carved_top = carved.measurement.top_z
    if abs(carved_top - top) <= max(CARVE_DEPTH_TOLERANCE[0], CARVE_DEPTH_TOLERANCE[1] * measured):
        return carved
    measurement = measure_hull([outline.view], support_z, config, measured, "depth")
    camera = outline.view.camera.name
    others = ", ".join(o.view.camera.name for o in carved.outlines if o is not outline)
    measurement.warnings.append(
        f"the outlines carve its top to {carved_top - support_z:.3f} m but {camera}'s depth "
        f"measures {measured:.3f} m ({others} likely sees it partly hidden): measured from "
        f"{camera} alone"
    )
    return Sighted(
        label=carved.label,
        score=outline.score,
        measurement=measurement,
        outlines=[outline],
        ts=outline.ts,
    )


def lift_views(
    outlines: Sequence[Outline],
    queries: list[str],
    *,
    support_z: float,
    first: str | None = None,
    config: HullConfig | None = None,
    height: float | None = None,
) -> list[list[Sighted]]:
    """Each query's objects: its outlines matched across cameras and measured.

    ``first`` is the camera matching starts from (the overview camera, which sees the whole
    scene). Objects seen from several cameras come first, then from left to right (world x).
    An object that cannot be measured is left out. ``height``: every object's height above
    the support, for the ones only one camera sees.
    """
    answers: list[list[Sighted]] = []
    for j, query in enumerate(queries):
        mine = {id(outline.view): outline for outline in outlines if outline.query == j}
        objects = []
        for group in match_views([outline.view for outline in mine.values()], first=first):
            try:
                objects.append(
                    measure_outlines([mine[id(view)] for view in group], support_z, config, height)
                )
            except ValueError as error:
                logger.info("localize: an object could not be measured", query=query, error=error)
        objects.sort(key=lambda o: (o.measurement.single_view, float(o.measurement.center[0])))
        answers.append(objects)
    return answers


def as_localizations(
    answers: list[list[Sighted]], world_frame: str, accept_score: float = 0.0
) -> list[list[Localization]]:
    """Each query's objects scoring ``accept_score`` or more, as localize answers."""
    out = []
    for objects in answers:
        kept = [o for o in objects if o.score >= accept_score]
        out.append(
            [
                o.as_localization(
                    world_frame,
                    o.score - max((r.score for r in kept if r is not o), default=o.score - 1.0),
                )
                for o in kept
            ]
        )
    return out


class RgbLocalizer:
    """Localize for an RGB-only rig, posed by tf: answers from one moment's pictures.

    Args:
        config: The support, the moment's tolerances, the overview camera.
        rig: The cameras, whose colour streams hold the pictures, and tf.
        models: The detector and segmenter, and their score shifts.
        params: The rig's thresholds (``candidate_floor``, ``accept_score``).
        self_mask: The robot's links (``config.self_mask`` loaded), or None.
    """

    def __init__(
        self,
        config: RgbLocalizeConfig,
        rig: Rig,
        models: DanDetector,
        params: LocalizeParams,
        self_mask: LinkHulls | None = None,
    ) -> None:
        self._config = config
        self._rig = rig
        self._models = models
        self._params = params
        self._self_mask = self_mask
        self._lock = threading.Lock()
        # The newest localize answer's objects, by id.
        self._sighted: dict[str, Sighted] = {}

    def pictures(self, frames: Mapping[str, Image]) -> list[PosedPicture]:
        """Each picture with its camera posed by tf at its stamp, and the robot's pixels
        blind. A camera without a pose then is left out."""
        tolerance = self._config.tf_tolerance_s
        posed = []
        for frame, image in frames.items():
            camera = self._rig.view(frame, image.ts, tolerance)
            if camera is None:
                logger.warning("localize: no camera pose", frame=frame, ts=image.ts)
                continue
            blind = None
            if self._self_mask is not None:
                blind = self._self_mask.tf_mask(
                    camera,
                    self._rig.tf,
                    image.ts,
                    world_frame=self._rig.world_frame,
                    tolerance=tolerance,
                )
            posed.append(PosedPicture(image, camera, blind))
        return posed

    def locate(
        self,
        queries: list[str],
        ts: float | None = None,
        *,
        threshold: float | None = None,
        support_z: float | None = None,
        overrides: dict[str, Any] | None = None,
    ) -> list[list[Sighted]]:
        """Each query's objects in the pictures every camera took at ``ts`` (the newest
        common moment by default), measured from their silhouettes."""
        frames = synced_frames(self._rig, ts, self._config.sync_tolerance_s)
        if not frames:
            return [[] for _ in queries]
        params = self._models.shifted(self._params, overrides)
        outlines = detect_views(
            self.pictures(frames),
            queries,
            detector=self._models.detector,
            segmenter=self._models.segmenter,
            threshold=params.candidate_floor if threshold is None else threshold,
        )
        return lift_views(
            outlines,
            queries,
            support_z=self._config.support_z if support_z is None else support_z,
            first=self._config.overview_camera,
        )

    def time_range(self) -> tuple[float, float]:
        """The first and newest stamps over every camera's pictures.

        Raises:
            LookupError: No camera has a picture yet.
        """
        ranges = [
            camera.color.get_time_range()
            for camera in self._rig.cameras.values()
            if camera.color.count()
        ]
        if not ranges:
            raise LookupError("no camera has a picture yet")
        return min(lo for lo, _ in ranges), max(hi for _, hi in ranges)

    def localize(
        self, queries: list[str], lo: float, hi: float, overrides: dict[str, Any] | None = None
    ) -> tuple[list[list[Localization]], int]:
        """The window's answer: the objects at the newest moment every camera saw in it.

        Returns:
            Each query's accepted objects, and how many cameras had a picture in the window.
        """
        newest = []
        for camera in self._rig.cameras.values():
            try:
                newest.append(float(camera.color.time_range(lo, hi).last().ts))
            except LookupError:
                continue
        if not newest:
            return [[] for _ in queries], 0
        found = self.locate(queries, min(newest), overrides=overrides)
        params = self._models.shifted(self._params, overrides)
        with self._lock:
            self._sighted = {o.instance_id: o for objects in found for o in objects}
        return as_localizations(found, self._rig.world_frame, params.accept_score), len(newest)

    def measured(self, instance_id: str) -> Sighted | None:
        """The newest answer's object with this id, with its silhouette measurement."""
        with self._lock:
            return self._sighted.get(instance_id)
