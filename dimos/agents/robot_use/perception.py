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

"""What the robot API sees: outlines found in an episode's pictures, objects measured from
them, and pictures marked up for the agent.

It runs on the localize pieces: each picture is a ``PosedPicture`` (its camera posed by tf at
the picture's stamp, the arms' own pixels blind by ``LinkHulls``), SAM 3 finds the outlines
(``detect_views``), and outlines are matched across cameras and measured from their
silhouettes (``lift_views``, ``measure_outlines``). Measured objects go to the planner's
object memory (``SceneMemorySpec``).
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
import dataclasses
from typing import Any

import numpy as np
from numpy.typing import NDArray

from dimos.agents.robot_use import geometry, types as api
from dimos.agents.robot_use.episode import Episode, Found, Snapshot
from dimos.agents.robot_use.robot import RobotUseArm
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.perception.localize.rgb import (
    Outline,
    PosedPicture,
    Sighted,
    detect_views,
    detection_mask,
    lift_views,
    measure_outlines,
)

#: Mark colours, in turn.
COLORS = [(255, 64, 64), (64, 200, 64), (64, 128, 255), (255, 200, 0), (255, 0, 255), (0, 220, 220)]
#: ``look(grid=True)`` lines are this many pixels apart.
GRID_PX = 80
#: ``look(crop=...)`` enlarges a crop to about this many rows (at most 4x).
CROP_ROWS = 480


def find(
    ep: Episode,
    snap: Snapshot,
    cams: Sequence[str],
    text: str,
    *,
    threshold: float,
    box: Sequence[float] | None = None,
    depth: bool = True,
) -> list[api.Mask]:
    """Every ``text`` outline in ``cams``' pictures of ``snap``, best first, kept by mask id.

    Outlines that are mostly the robot's own arm are left out; the arm's pixels are blind to
    ``measure``. ``depth``: outlines keep their camera's depth (``snap.depths``), which then
    settles a single view's height.
    """
    if ep.detector is None:
        raise api.RobotError("segmentation is not available in this run")
    pictures = []
    for cam in cams:
        if cam not in snap.images:
            continue
        camera = ep.camera(snap, cam)
        image = Image.from_numpy(
            snap.images[cam],
            format=ImageFormat.RGB,
            frame_id=camera.info.frame_id,
            ts=ep.ctx.cameras.stamp(snap, cam),
        )
        depth_image = snap.depths.get(cam) if depth else None
        if depth_image is not None and depth_image.data.shape[:2] != snap.images[cam].shape[:2]:
            depth_image = None  # not aligned to the colour picture
        pictures.append(PosedPicture(image, camera, ep.robot_pixels(snap, cam), depth_image))
    boxes = [[float(v) for v in box]] if box is not None else None
    outlines = detect_views(
        pictures, [text], detector=ep.detector, threshold=threshold, boxes=boxes
    )
    found = []
    shapes = []
    for outline in outlines:
        pixels = detection_mask(outline.detection)
        rows, cols = np.nonzero(pixels)
        mask = api.Mask(
            id=len(ep.masks) + 1,
            label=text,
            camera=outline.view.camera.name,
            snapshot=snap.index,
            score=round(outline.score, 3),
            center_px=[round(float(cols.mean()), 1), round(float(rows.mean()), 1)],
            box_px=[float(cols.min()), float(rows.min()), float(cols.max()), float(rows.max())],
            area_px=int(pixels.sum()),
        )
        ep.masks[mask.id] = Found(mask, outline)
        found.append(mask)
        shapes.append({**mask.to_dict(), "outline": contours(pixels)})
    # For viewers (the live view): every mask's outline, in its picture's pixels, and the
    # pictures themselves.
    ep.ctx.events(
        "segmentation",
        {
            "text": text,
            "cams": list(cams),
            "snapshot": snap.index,
            "masks": shapes,
            "pictures": save_pictures(ep, snap, [c for c in cams if c in snap.images]),
        },
    )
    return found


#: The JPEG quality of the pictures ``find`` keeps in the episode's log folder.
PICTURE_QUALITY = 85


def save_pictures(ep: Episode, snap: Snapshot, cams: Sequence[str]) -> dict[str, str]:
    """Write ``snap``'s pictures from ``cams`` to the episode's ``pictures`` folder (once
    each); their paths relative to the log folder, by camera."""
    import cv2  # heavy native extension: imported where it is used

    folder = ep.ctx.log_dir / "pictures"
    saved = {}
    for cam in cams:
        name = f"snapshot{snap.index}_{cam}.jpg"
        path = folder / name
        if not path.exists():
            folder.mkdir(parents=True, exist_ok=True)
            bgr = cv2.cvtColor(snap.images[cam], cv2.COLOR_RGB2BGR)
            cv2.imwrite(str(path), bgr, [cv2.IMWRITE_JPEG_QUALITY, PICTURE_QUALITY])
        saved[cam] = f"pictures/{name}"
    return saved


#: A mask outline's largest deviation from the mask's edge, pixels.
OUTLINE_TOLERANCE_PX = 1.5


def contours(mask: NDArray[np.bool_]) -> list[list[list[int]]]:
    """``mask``'s outer edges as pixel polygons ``[[u, v], ...]``, simplified to within
    ``OUTLINE_TOLERANCE_PX``; the biggest first."""
    import cv2  # heavy native extension: imported where it is used

    found, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    found = sorted(found, key=cv2.contourArea, reverse=True)
    return [
        cv2.approxPolyDP(c, OUTLINE_TOLERANCE_PX, True).reshape(-1, 2).astype(int).tolist()
        for c in found
        if len(c) >= 3
    ]


def mask_ids(ep: Episode, masks: Any) -> list[int]:
    """The episode's mask ids the agent named: ids or ``Mask``s, one or a list."""
    items = masks if isinstance(masks, (list, tuple)) else [masks]
    ids = []
    for item in items:
        mask_id = int(item.id if isinstance(item, api.Mask) else item)
        if mask_id not in ep.masks:
            raise api.RobotError(f"no mask #{mask_id}")
        ids.append(mask_id)
    return ids


def thing(sighted: Sighted, ids: list[int]) -> api.Thing:
    """The agent's view of a measured object, from the outlines with mask ``ids``."""
    measured = sighted.as_dict()
    for key in ("id", "score", "ts"):
        measured.pop(key)
    return api.Thing(**measured, masks=ids)


def measure(
    ep: Episode, ids: list[int], support_z: float, height: float | None = None
) -> tuple[api.Thing, Sighted]:
    """One object resting at ``support_z``, from the outlines with mask ``ids`` (``height``:
    its height, when the caller knows it)."""
    outlines = [ep.masks[i].outline for i in ids]
    keep_inputs(ep, ids, outlines, support_z)
    try:
        sighted = measure_outlines(outlines, support_z, height=height)
    except ValueError as error:
        raise api.NotFound(f"cannot measure masks {ids}: {error}") from error
    return thing(sighted, ids), sighted


def locate(
    ep: Episode, masks: list[api.Mask], overview: str | None, height: float | None = None
) -> list[tuple[api.Thing, Sighted]]:
    """``find``'s outlines of one label, matched across cameras (``overview`` first) and
    measured: objects seen from several cameras first, then from left to right (``height``:
    theirs, when the caller knows it)."""
    support_z = ep.ctx.table_z
    ids = {id(ep.masks[m.id].outline): m.id for m in masks}
    outlines = [ep.masks[m.id].outline for m in masks]
    (objects,) = lift_views(
        outlines, [masks[0].label], support_z=support_z, first=overview, height=height
    )
    located = []
    for sighted in objects:
        found = [ids[id(outline)] for outline in sighted.outlines]
        keep_inputs(ep, found, sighted.outlines, support_z)
        located.append((thing(sighted, found), sighted))
    return located


def within_reach(
    ep: Episode,
    snap: Snapshot,
    located: list[tuple[api.Thing, Sighted]],
    arms: Mapping[str, RobotUseArm],
) -> tuple[list[tuple[api.Thing, Sighted]], list[api.Thing]]:
    """``located`` split into what some arm can reach and what lies wholly beyond every
    arm's reach (``RobotUseArm.reach_m``; arms without one reach everything): an object's
    nearest side, from its centre less half its widest footprint, from the arm's base."""
    limits = {name: arm.reach_m for name, arm in arms.items()}
    if not located or any(limit is None for limit in limits.values()):
        return located, []
    bases = ep.frames(snap, [arms[name].base_frame for name in limits])
    kept, beyond = [], []
    for thing, sighted in located:
        centre = np.asarray(thing.center, dtype=float)
        half = max(thing.size[:2]) / 2
        reachable = any(
            np.linalg.norm(centre - bases[arms[name].base_frame][:3, 3]) - half <= limit
            for name, limit in limits.items()
            if arms[name].base_frame in bases and limit is not None
        )
        if reachable or not bases:
            kept.append((thing, sighted))
        else:
            beyond.append(thing)
    return kept, beyond


def remember(ep: Episode, objects: list[Sighted], replace: str | None) -> None:
    """Measured objects to the planner's memory (``replace``: a label that starts over)."""
    if ep.scene is None or not objects:
        return
    bare = [dataclasses.replace(sighted, outlines=[]) for sighted in objects]
    ep.scene_call("remember_objects", bare, [replace] if replace else [])


def keep_inputs(ep: Episode, ids: list[int], outlines: Sequence[Outline], support_z: float) -> None:
    """With ``keep_measurements``: a measurement's inputs in the episode's log, for offline
    analysis (``measure/<n>_<ids>.npz``)."""
    if not ep.ctx.keep_measurements:
        return
    folder = ep.ctx.log_dir / "measure"
    folder.mkdir(exist_ok=True)
    arrays: dict[str, Any] = {"support_z": support_z, "ids": np.array(ids)}
    for index, outline in enumerate(outlines):
        view = outline.view
        blind = view.blind if view.blind is not None else np.zeros_like(view.mask)
        arrays[f"mask_{index}"] = np.packbits(view.mask)
        arrays[f"blind_{index}"] = np.packbits(blind)
        arrays[f"shape_{index}"] = np.array(view.mask.shape)
        arrays[f"K_{index}"] = view.camera.K
        arrays[f"D_{index}"] = np.asarray(view.camera.info.D or [], dtype=np.float64)
        arrays[f"pose_{index}"] = view.camera.world_from_optical
        arrays[f"name_{index}"] = np.array(view.camera.name)
        arrays[f"stamp_{index}"] = np.array(outline.ts)
    count = len(list(folder.glob("*.npz")))
    np.savez_compressed(folder / f"{count:03d}_{'_'.join(map(str, ids))}.npz", **arrays)


def annotate(
    ep: Episode,
    snap: Snapshot,
    cam: str,
    marks: dict[str, Any],
    masks: Sequence[int],
    grid: bool,
) -> NDArray[np.uint8]:
    """``cam``'s picture of ``snap`` with a pixel grid, outlines and world points drawn on."""
    import cv2  # heavy native extension: imported where it is used

    image = snap.images[cam].copy()
    if grid:
        for u in range(0, image.shape[1], GRID_PX):
            cv2.line(image, (u, 0), (u, image.shape[0]), (255, 255, 255), 1)
            cv2.putText(
                image, str(u), (u + 2, 12), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (255, 255, 0), 1
            )
        for v in range(0, image.shape[0], GRID_PX):
            cv2.line(image, (0, v), (image.shape[1], v), (255, 255, 255), 1)
            cv2.putText(
                image, str(v), (2, v + 12), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (255, 255, 0), 1
            )
    for index, mask_id in enumerate(masks):
        found = ep.masks.get(int(mask_id))
        if found is None or found.mask.camera != cam:
            continue
        color = COLORS[index % len(COLORS)]
        contours, _ = cv2.findContours(
            found.outline.view.mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
        )
        cv2.drawContours(image, contours, -1, color, 2)
        u, v = (int(x) for x in found.mask.center_px)
        cv2.putText(image, f"#{mask_id}", (u, v), cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 2)
    camera = ep.camera(snap, cam)
    for index, (label, point) in enumerate(marks.items()):
        uv, depth = camera.project(geometry.as_xyz(point, "mark")[None])
        if depth[0] <= 0:
            continue
        u, v = (round(float(x)) for x in uv[0])
        color = COLORS[index % len(COLORS)]
        cv2.drawMarker(image, (u, v), color, cv2.MARKER_CROSS, 14, 2)
        cv2.putText(image, label, (u + 6, v - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45, color, 1)
    return image


def crop(image: NDArray[np.uint8], box: Sequence[int]) -> NDArray[np.uint8]:
    """``image`` cropped to ``box`` ``(u0, v0, u1, v1)``, enlarged for a closer look."""
    import cv2  # heavy native extension: imported where it is used

    u0, v0, u1, v1 = (int(v) for v in box)
    image = image[max(v0, 0) : v1, max(u0, 0) : u1]
    scale = max(1, min(4, CROP_ROWS // max(image.shape[0], 1)))
    return np.asarray(
        cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_CUBIC),
        dtype=np.uint8,
    )
