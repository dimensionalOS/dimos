# Copyright 2026-2027 Dimensional Inc.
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

"""Offline COLMAP preparation of a static, single-lens walkthrough.

This step produces image evidence and camera poses up to a similarity. It
does not assign metres, fabricate depth or install anything on the robot.
"""

from __future__ import annotations

from collections.abc import Iterator, Mapping, Sequence
from contextlib import closing
from fractions import Fraction
import hashlib
import importlib
from itertools import pairwise
import json
import os
from pathlib import Path
import shutil
import sqlite3
import sys
from types import ModuleType
from typing import TYPE_CHECKING, Any, Literal

import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, ConfigDict, Field

from dimos.perception.fiducial.marker_pose import create_aruco_detector
from dimos.real2sim.survey.landmarks import (
    CameraView,
    MetricLength,
    Pixel,
    Reconstruction,
    Review,
    review_regions,
)
from dimos.real2sim.survey.registration import CameraIntrinsics

if TYPE_CHECKING:
    import cv2


_MAX_HZ = 12


def load_colmap() -> ModuleType:
    """Load pycolmap after MuJoCo USD without binding to USD's global native symbols."""
    if "mujoco._usd" not in sys.modules or not hasattr(os, "RTLD_DEEPBIND"):
        return importlib.import_module("pycolmap")
    # On Linux the MuJoCo USD plug-in loads libusd globally. Without local
    # preference pycolmap 4.2 aborts inside OpenColorIO on the first SIFT image.
    flags = sys.getdlopenflags()
    try:
        sys.setdlopenflags(flags | os.RTLD_DEEPBIND)
        return importlib.import_module("pycolmap")
    finally:
        sys.setdlopenflags(flags)


class VideoFrame(BaseModel):
    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    image: str = Field(pattern=r"^frame_[0-9]+\.jpg$")
    sha256: str = Field(pattern=r"^[a-f0-9]{64}$")
    frame_index: int = Field(ge=0)
    timestamp_s: float
    sharpness: float = Field(ge=0)


class Clip(BaseModel):
    model_config = ConfigDict(frozen=True, extra="forbid", allow_inf_nan=False)
    sha256: str = Field(pattern=r"^[a-f0-9]{64}$")
    frames: tuple[VideoFrame, ...]
    width: int
    height: int
    rotation_deg: int
    requested_hz: float
    excluded: tuple[tuple[int, int], ...] = ()
    refine: tuple[tuple[int, int], ...] = Field(default=(), exclude_if=lambda v: not v)
    subdivisions: int = Field(default=1, exclude_if=lambda v: v == 1)
    timestamp_source: Literal["video_pts"] = "video_pts"
    intrinsics: CameraIntrinsics | None = None


def colmap_lens(
    camera: CameraIntrinsics, width: int, height: int
) -> tuple[float, float, float, float]:
    """Convert OpenCV pixel centres to COLMAP's half-pixel origin, without changing optics."""
    if (camera.width, camera.height) != (width, height):
        raise ValueError("Provide intrinsics at the upright extracted resolution")
    k, *other = camera.distortion
    if camera.fx != camera.fy or any(other):
        raise ValueError(
            "The survey uses SIMPLE_RADIAL. Supply square pixels and k1 only, or a rectified clip."
        )
    return camera.fx, camera.cx + 0.5, camera.cy + 0.5, k


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def extract_views(
    video: Path,
    folder: Path,
    *,
    hz: float = 3.0,
    max_size: int = 1600,
    exclude: tuple[tuple[int, int], ...] = (),
    include: tuple[tuple[int, int], ...] = (),
    refine: tuple[tuple[int, int], ...] = (),
    subdivisions: int = 2,
    intrinsics: CameraIntrinsics | None = None,
) -> Clip:
    """Keep each sharpest base sample and add finer samples in the requested frame ranges.

    Apply exclusions first. The base sampling rate also controls the later reserved
    view selection, independent of the additional samples used for registration.
    """
    import cv2

    if not 0 < hz <= _MAX_HZ or max_size < 0:
        raise ValueError("Check extraction rate and maximum image dimension")
    if refine and (subdivisions < 2 or hz * subdivisions > _MAX_HZ):
        raise ValueError(f"Refinement requires at least two subdivisions and at most {_MAX_HZ} Hz")
    if any(start < 0 or end < start for start, end in (*exclude, *include, *refine)):
        raise ValueError("Expected inclusive nonnegative frame intervals")
    images = folder / "images"
    images.mkdir(parents=True, exist_ok=False)
    selected: list[VideoFrame] = []
    rate = Fraction(str(hz))
    first: Fraction | None = None
    last: Fraction | None = None
    geometry: tuple[int, int, int] | None = None
    best: dict[int | None, tuple[VideoFrame, bytes]] = {}
    bucket = -1

    def save_bucket() -> None:
        # A frame can win both its subinterval and the full interval.
        unique = {f.frame_index: (f, data) for f, data in best.values()}
        for i in sorted(unique):
            winner, encoded = unique[i]
            (images / winner.image).write_bytes(encoded)
            selected.append(winner)
        best.clear()

    av = importlib.import_module("av")
    with av.open(str(video)) as container:
        if not container.streams.video:
            raise ValueError("No video track")
        for index, frame in enumerate(container.decode(video=0)):
            if frame.pts is None or frame.time_base is None:
                raise ValueError("Video requires presentation timestamps")
            # Keep exact timestamps through bucketing, even for clips with a large PTS origin.
            timestamp = frame.pts * frame.time_base
            if last is not None and timestamp <= last:
                raise ValueError("Video requires increasing presentation timestamps")
            last = timestamp
            if first is None:
                first = last
            if any(start <= index <= end for start, end in exclude):
                continue
            if include and not any(start <= index <= end for start, end in include):
                continue
            elapsed = (last - first) * rate
            slot = int(elapsed)
            if slot != bucket:
                save_bucket()
                bucket = slot
            rotation = frame.rotation
            current = (frame.width, frame.height, rotation)
            if geometry is None:
                geometry = current
            if geometry != current or rotation % 90:
                raise ValueError("Expected fixed resolution and a constant right-angle rotation")
            bgr = np.asarray(frame.to_ndarray(format="bgr24"), dtype=np.uint8)
            scale = max_size / max(frame.width, frame.height) if max_size else 1.0
            if scale < 1:
                if round(min(frame.width, frame.height) * scale) < 1:
                    raise ValueError("Maximum image dimension is too small for this aspect ratio")
                bgr = np.asarray(
                    cv2.resize(bgr, (0, 0), fx=scale, fy=scale, interpolation=cv2.INTER_AREA),
                    dtype=np.uint8,
                )
            bgr = np.rot90(bgr, k=rotation // 90)
            height, width = bgr.shape[:2]
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            sharpness = float(cv2.Laplacian(gray, cv2.CV_32F).var())
            bins: list[int | None] = [None]
            if any(start <= index <= end for start, end in refine):
                bins.append(int(elapsed * subdivisions))
            won = [b for b in bins if b not in best or sharpness > best[b][0].sharpness]
            if not won:
                continue
            ok, data = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 96])
            if not ok:
                raise ValueError("Could not encode the selected frame")
            jpeg = data.tobytes()
            candidate = VideoFrame(
                image=f"frame_{index:08d}.jpg",
                frame_index=index,
                sha256=hashlib.sha256(jpeg).hexdigest(),
                timestamp_s=float(last),
                sharpness=sharpness,
            )
            for b in won:
                best[b] = (candidate, jpeg)
    if geometry is None:
        raise ValueError("Video contained no frames")
    save_bucket()
    clip = Clip(
        sha256=sha256(video),
        frames=tuple(selected),
        width=width,
        height=height,
        rotation_deg=geometry[2],
        requested_hz=hz,
        excluded=exclude,
        refine=refine,
        subdivisions=subdivisions if refine else 1,
        intrinsics=intrinsics,
    )
    (folder / "clip.json").write_text(clip.model_dump_json(indent=2))
    return clip


def thumbnail(path: Path) -> NDArray[np.float64]:
    """Low-cost proposal for choosing spatially similar frames before SIFT matching."""
    import cv2

    image = cv2.imread(str(path), cv2.IMREAD_REDUCED_COLOR_8)
    if image is None:
        raise ValueError(f"Cannot read {path.name}")
    grid = cv2.resize(image, (16, 10), interpolation=cv2.INTER_AREA).astype(float)
    return np.asarray((grid - grid.mean()) / max(grid.std(), 1.0), dtype=float).ravel()


def revisit_pairs(folder: Path, names: list[str], count: int) -> list[tuple[str, str]]:
    """Propose nonlocal matches by spatial brightness and color. COLMAP verifies each pair."""
    if count <= 0 or len(names) <= 12:
        return []
    matrix = np.stack([thumbnail(folder / "images" / name) for name in names])
    pairs = set()
    for i, desc in enumerate(matrix):
        costs = np.linalg.norm(matrix - desc, axis=1)
        used = [i]
        for j in np.argsort(costs):
            if abs(i - j) <= 10 or any(abs(u - j) < 3 for u in used):
                continue
            pairs.add((names[min(i, j)], names[max(i, j)]))
            used.append(int(j))
            if len(used) > count:
                break
    return sorted(pairs)


def reconstruct(folder: Path, *, threads: int = 4, revisits: int = 0) -> Reconstruction:
    """Register a connected set of full-resolution views. Keep failed attempts on disk."""
    clip = Clip.model_validate_json((folder / "clip.json").read_bytes())
    images = folder / "images"
    names = [row.image for row in clip.frames]
    if len(names) < 8 or not 1 <= threads <= 32:
        raise ValueError("Expected at least eight views and 1 to 32 worker threads")
    if len(set(names)) != len(names) or set(names) != {p.name for p in images.glob("*.jpg")}:
        raise ValueError("Selected frames do not match the image directory")
    if any(sha256(images / frame.image) != frame.sha256 for frame in clip.frames):
        raise ValueError("Selected image bytes have changed since extraction")
    database = folder / "features.db"
    if database.exists():
        raise FileExistsError("Use a new folder to keep an independent camera solution")
    # Loading COLMAP registers a separate OpenMP runtime on macOS. Leave
    # extraction and review usable in processes that also load Torch.
    pc = load_colmap()
    sparse = folder / "sparse"
    sparse.mkdir()
    extraction = pc.FeatureExtractionOptions(num_threads=threads)
    extraction.sift.max_num_features = 8192
    reader = pc.ImageReaderOptions(camera_model="SIMPLE_RADIAL")
    if clip.intrinsics:
        params = colmap_lens(clip.intrinsics, clip.width, clip.height)
        reader.camera_params = ",".join(map(str, params))
    pc.extract_features(
        database,
        images,
        image_names=names,
        camera_mode=pc.CameraMode.SINGLE,
        reader_options=reader,
        extraction_options=extraction,
        device=pc.Device.cpu,
    )
    pc.match_sequential(
        database,
        matching_options=pc.FeatureMatchingOptions(num_threads=threads, guided_matching=True),
        pairing_options=pc.SequentialPairingOptions(
            num_threads=threads, overlap=min(10, len(names) - 1)
        ),
        device=pc.Device.cpu,
    )
    pairs = revisit_pairs(folder, names, revisits)
    if pairs:
        path = folder / "revisits.txt"
        path.write_text("".join(f"{a} {b}\n" for a, b in pairs))
        pc.match_image_pairs(
            database,
            matching_options=pc.FeatureMatchingOptions(num_threads=threads, guided_matching=True),
            pairing_options=pc.ImportedPairingOptions(match_list_path=path),
            device=pc.Device.cpu,
        )
    return _solve(folder, clip, threads, False)


def _bridges(
    names: list[str], known: set[str], window: int, stride: int
) -> Iterator[tuple[str, str]]:
    """Pair every miss with nearby views and a strided sample of registered views on either side."""
    for i, first in enumerate(names):
        for j in range(i):
            second = names[j]
            if (first in known) == (second in known):
                continue
            registered = i if first in known else j
            if i - j <= window or registered % stride == 1 % stride:
                yield first, second


def recover(
    capture: Path, output: Path, *, threads: int = 4, window: int = 86, stride: int = 5
) -> Reconstruction:
    """Retry a disconnected capture on a new database. Reuse descriptors, never the grade.

    Match frames outside the largest component to nearby registered views and
    a strided sample of distant candidates. Keep the original metric checks.
    """
    if not 1 <= threads <= 32 or window < 1 or stride < 1:
        raise ValueError("Choose 1 to 32 threads and positive search window and stride")
    clip = Clip.model_validate_json((capture / "clip.json").read_bytes())
    original = Reconstruction.model_validate_json((capture / "cameras.json").read_bytes())
    names = [frame.image for frame in clip.frames]
    if (
        original.clip_sha256 != sha256(capture / "clip.json")
        or original.video_sha256 != clip.sha256
    ):
        raise ValueError("Camera solution belongs to a different selection of frames")
    if any(sha256(capture / "images" / frame.image) != frame.sha256 for frame in clip.frames):
        raise ValueError("Selected image bytes have changed since extraction")
    if not (capture / "features.db").is_file():
        raise ValueError("Need the original feature database. Run register again in a new folder")
    known = set(original.views)
    if not known or not known.issubset(names) or len(known) == len(names):
        raise ValueError("Expected a partially registered set of images")
    output.mkdir()
    images = output / "images"
    images.mkdir()
    for name in names:
        shutil.copyfile(capture / "images" / name, images / name)
    shutil.copyfile(capture / "clip.json", output / "clip.json")
    database = output / "features.db"
    with (
        closing(
            sqlite3.connect((capture / "features.db").resolve().as_uri() + "?mode=ro", uri=True)
        ) as source,
        closing(sqlite3.connect(database)) as dest,
    ):
        source.backup(dest)
    path = output / "bridges.txt"
    with path.open("x") as stream:
        for first, second in _bridges(names, known, window, stride):
            stream.write(f"{first} {second}\n")
    pc = load_colmap()
    pc.match_image_pairs(
        database,
        matching_options=pc.FeatureMatchingOptions(num_threads=threads, guided_matching=True),
        pairing_options=pc.ImportedPairingOptions(match_list_path=path, block_size=300),
        device=pc.Device.cpu,
    )
    (output / "sparse").mkdir()
    return _solve(output, clip, threads, True)


def _solve(folder: Path, clip: Clip, threads: int, retry: bool) -> Reconstruction:
    pc = load_colmap()
    database, images, sparse = folder / "features.db", folder / "images", folder / "sparse"
    options = pc.IncrementalPipelineOptions(num_threads=threads, random_seed=42, min_model_size=6)
    options.mapper.init_min_tri_angle = 10
    if clip.intrinsics:
        options.ba_refine_focal_length = False
        options.ba_refine_principal_point = False
        options.ba_refine_extra_params = False
        options.mapper.abs_pose_refine_focal_length = False
        options.mapper.abs_pose_refine_extra_params = False
    if retry:
        options.min_num_matches = 11
        options.mapper.init_min_tri_angle = 9
        options.mapper.abs_pose_min_num_inliers = 14
        options.mapper.abs_pose_min_inlier_ratio = 0.12
        options.mapper.max_reg_trials = 8
        options.mapper.filter_min_tri_angle = 0.85
    models = pc.incremental_mapping(database, images, sparse, options=options)
    if not models:
        raise ValueError("No connected views. Record a lateral arc with textured features in view")
    key, scene = max(models.items(), key=lambda item: item[1].num_reg_images())
    registered: dict[str, CameraView] = {}
    for image_id in scene.reg_image_ids():
        image = scene.image(image_id)
        cam = image.camera
        if cam is None:
            raise ValueError(f"No optical model for {image.name}")
        pose = image.cam_from_world()
        if cam.model != pc.CameraModelId.SIMPLE_RADIAL or (cam.width, cam.height) != (
            clip.width,
            clip.height,
        ):
            raise ValueError("Expected one SIMPLE_RADIAL camera at the extracted resolution")
        registered[image.name] = CameraView(
            center=image.projection_center().tolist(),
            camera_from_world=pose.rotation.matrix().tolist(),
            intrinsics=cam.params.tolist(),
            width=cam.width,
            height=cam.height,
        )
    solution = Reconstruction(
        video_sha256=clip.sha256,
        clip_sha256=sha256(folder / "clip.json"),
        colmap=pc.__version__,
        model_id=key,
        total_views=len(clip.frames),
        views=registered,
        points=scene.num_points3D(),
        rms_point_error_px=float(
            np.sqrt(np.mean([point.error**2 for point in scene.points3D.values()]))
        )
        if scene.num_points3D()
        else None,
    )
    (folder / "cameras.json").write_text(solution.model_dump_json(indent=2))
    (folder / "fit-review.json").write_text(
        json.dumps(fit_review(clip, scene), allow_nan=False, indent=2) + "\n"
    )
    solution.check()
    return solution


def fit_review(clip: Clip, scene: Any) -> dict[str, Any]:
    """Show motion and sparse support in the selected component before choosing references.

    Distances are in SfM units. Count each triangulated point once per view even
    if multiple features in that view belong to the same track.
    """
    ids = {scene.image(i).name: i for i in scene.reg_image_ids()}
    frames = [f for f in clip.frames if f.image in ids]
    order = {ids[f.image]: i for i, f in enumerate(frames)}
    tracks: list[set[int]] = [set() for _ in frames]
    peers: list[set[int]] = [set() for _ in frames]
    points = np.empty((scene.num_points3D(), 4))
    for j, point in enumerate(scene.points3D.values()):
        points[j] = (*point.xyz, point.error)
        observers = {order[e.image_id] for e in point.track.elements}
        for i in observers:
            tracks[i].add(j)
            peers[i].update(observers)

    views: dict[str, dict[str, Any]] = {}
    for i, frame in enumerate(frames):
        image = scene.image(ids[frame.image])
        earlier = sum(p < i for p in peers[i])
        later = sum(p > i for p in peers[i])
        row = views[frame.image] = dict(
            frame_index=frame.frame_index,
            timestamp_s=frame.timestamp_s,
            sharpness=frame.sharpness,
            tracks=len(tracks[i]),
            peer_views=earlier + later,
            earlier_peers=earlier,
            later_peers=later,
        )
        if tracks[i]:
            visible = points[list(tracks[i])]
            z = image.cam_from_world().matrix()[2]
            row["median_optical_z"] = float(np.median(visible[:, :3] @ z[:3] + z[3]))
            row["median_point_error_px"] = float(np.median(visible[:, 3]))

    steps = []
    for i, (a, b) in enumerate(pairwise(frames)):
        dt = b.timestamp_s - a.timestamp_s
        start = scene.image(ids[a.image]).projection_center()
        end = scene.image(ids[b.image]).projection_center()
        step = float(np.linalg.norm(end - start))
        steps.append(
            dict(
                from_image=a.image,
                to_image=b.image,
                step=step,
                dt_s=dt,
                speed=step / dt,
                shared_tracks=len(tracks[i] & tracks[i + 1]),
            )
        )
    return _rank_fit(views, steps, [f.image for f in clip.frames if f.image not in ids])


def _rank_fit(
    views: dict[str, dict[str, Any]], steps: list[dict[str, Any]], unregistered: list[str]
) -> dict[str, Any]:
    """Rank measured excursions without applying a scene-specific rejection threshold."""
    depths = {k: v["median_optical_z"] for k, v in views.items() if "median_optical_z" in v}
    median = float(np.median(list(depths.values()))) if depths else None
    if median:
        for name, depth in depths.items():
            views[name]["depth_ratio"] = depth / median
    return dict(
        selected=len(views) + len(unregistered),
        registered=len(views),
        unregistered=unregistered,
        units="relative",
        median_optical_z=median,
        by_depth=sorted(depths, key=depths.__getitem__, reverse=True),
        by_speed=sorted(steps, key=lambda s: s["speed"], reverse=True),
        views=views,
    )


def fit_review_summary(path: Path) -> dict[str, Any]:
    """Highlight extrema and gaps in track support without excluding any cameras."""
    review = json.loads(path.read_bytes())
    steps = review["by_speed"]
    deepest = review["by_depth"][0]
    return dict(
        report=str(path),
        largest_step=max(steps, key=lambda s: s["step"]),
        fastest_step=steps[0],
        deepest=dict(image=deepest, depth_ratio=review["views"][deepest]["depth_ratio"]),
        no_shared_tracks=[
            [s["from_image"], s["to_image"]] for s in steps if not s["shared_tracks"]
        ],
    )


def _label(tile: NDArray[np.uint8], text: str, origin: tuple[int, int], size: float = 0.36) -> None:
    import cv2

    cv2.putText(tile, text, origin, cv2.FONT_HERSHEY_SIMPLEX, size, (205, 228, 237), 1, cv2.LINE_AA)


def _patch(frame: cv2.typing.MatLike, center: tuple[int, int]) -> NDArray[np.uint8]:
    """Enlarge a local image crop with absolute pixel rulers in the margins."""
    import cv2

    x, y = center
    radius, zoom = 25, 6
    top, left = 26, 38
    size = (2 * radius + 1) * zoom
    bottom, right = top + size, left + size
    yy, xx = np.mgrid[y - radius : y + radius + 1, x - radius : x + radius + 1]
    crop = cv2.remap(frame, xx.astype(np.float32), yy.astype(np.float32), cv2.INTER_NEAREST)
    tile = np.full((342, 350, 3), (36, 30, 26), dtype=np.uint8)
    tile[top:bottom, left:right] = cv2.resize(crop, (size, size), interpolation=cv2.INTER_NEAREST)
    for shift in range(-24, 25, 2):
        # COLMAP indexes pixel boundaries at integers and centres at half integers.
        offset = zoom * (radius + shift)
        horizontal, vertical = left + offset, top + offset
        length = 5 if shift % 10 == 0 else 2
        tile[top - length : top, horizontal] = 215
        tile[bottom : bottom + length, horizontal] = 215
        tile[vertical, left - length : left] = 215
        tile[vertical, right : right + length] = 215
        if shift % 10 == 0:
            _label(tile, str(x + shift), (horizontal - 13, 16))
            _label(tile, str(y + shift), (1, vertical + 4))
    return tile


def _review_frames(
    folder: Path, images: list[str], sources: set[str]
) -> tuple[Reconstruction, dict[str, VideoFrame]]:
    model = Reconstruction.model_validate_json((folder / "cameras.json").read_bytes())
    model.check()
    raw = (folder / "clip.json").read_bytes()
    if model.clip_sha256 != hashlib.sha256(raw).hexdigest():
        raise ValueError("Camera solution belongs to a different selection of frames")
    clip = Clip.model_validate_json(raw)
    if not images or len(set(images)) != len(images):
        raise ValueError("Request landmarks and distinct images for review")
    indexed = {f.image: f for f in clip.frames}
    requested = set(images) | sources
    if (
        model.video_sha256 != clip.sha256
        or len(indexed) != len(clip.frames)
        or requested - (indexed.keys() & model.views.keys())
    ):
        raise ValueError("Review needs registered images from the same clip")
    for image in requested - set(images):
        if sha256(folder / "images" / image) != indexed[image].sha256:
            raise ValueError(f"{image} bytes have changed since extraction")
    return model, indexed


def _frame_pixels(folder: Path, frame: VideoFrame, camera: CameraView) -> NDArray[np.uint8]:
    import cv2

    image = frame.image
    raw = (folder / "images" / image).read_bytes()
    if hashlib.sha256(raw).hexdigest() != frame.sha256:
        raise ValueError(f"{image} bytes have changed since extraction")
    array = cv2.imdecode(np.frombuffer(raw, dtype=np.uint8), cv2.IMREAD_COLOR)
    if array is None or array.shape[:2] != (camera.height, camera.width):
        raise ValueError(f"Image resolution changed for {image}")
    return np.asarray(array, dtype=np.uint8)


def marker_review(
    folder: Path,
    labels: Mapping[int, str],
    *,
    references: tuple[MetricLength, ...],
    checks: tuple[MetricLength, ...],
    check_views: Sequence[str],
    family: str = "DICT_4X4_50",
) -> Review:
    """Draft the normal landmark review for a walkaround with labelled ArUco centres.

    Select held-out images before detection. Never impute unseen centres
    with projected points, estimate scale from tag area or overwrite a review.
    """
    import cv2

    detector = create_aruco_detector(family)
    count = len(detector.getDictionary().bytesList)
    if len(set(labels.values())) != len(labels) or any(
        type(i) is not int or not 0 <= i < count for i in labels
    ):
        raise ValueError(f"Use distinct landmark names and integer {family} IDs")
    if not checks:
        raise ValueError("Provide at least one independent check length")
    digest = sha256(folder / "cameras.json")
    model, indexed = _review_frames(folder, list(check_views), set())
    if model.views.keys() - indexed.keys():
        raise ValueError("Unrecognized frame in camera solution")
    params = detector.getDetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    detector.setDetectorParameters(params)
    observations: dict[str, dict[str, Pixel]] = {label: {} for label in labels.values()}
    held_out: dict[str, dict[str, Pixel]] = {name: {} for name in check_views}
    for image, view in sorted(model.views.items()):
        corners, ids, _ = detector.detectMarkers(_frame_pixels(folder, indexed[image], view))
        if ids is None:
            continue
        seen: set[int] = set()
        for quad, marker_id in zip(corners, ids.flat, strict=True):
            key = int(marker_id)
            if key not in labels:
                continue
            if key in seen:
                raise ValueError(f"{image} contains multiple markers with ID {key}")
            seen.add(key)
            # OpenCV and COLMAP place the top-left pixel centre at 0 and
            # 0.5 respectively. Save independent measurements in both sets.
            point = view.quad_center(quad.reshape(4, 2).astype(np.float64) + 0.5)
            name = labels[key]
            if image in held_out:
                held_out[image][name] = point
            else:
                observations[name][image] = point
    for label, pixels in observations.items():
        if len(pixels) < 3:
            raise ValueError(f"{label} needs at least three registered views outside the checks")
    if sha256(folder / "cameras.json") != digest:
        raise ValueError("Camera solution changed during detection")
    return Review(
        camera_sha256=digest,
        observations=observations,
        references=references,
        checks=checks,
        image_checks=held_out,
    )


def review_sheet(
    folder: Path, anchors: dict[str, dict[str, Pixel]], images: list[str]
) -> NDArray[np.uint8]:
    """Show image evidence for independent annotation. No predicted observations are exported."""
    if not anchors:
        raise ValueError("Request landmarks for review")
    model, indexed = _review_frames(folder, images, set().union(*anchors.values()))
    regions = {name: review_regions(model, pixels) for name, pixels in anchors.items()}
    columns = []
    for image in images:
        array = _frame_pixels(folder, indexed[image], model.views[image])
        rows = []
        for name, locations in regions.items():
            caption = np.full((30, 350, 3), (29, 23, 19), dtype=np.uint8)
            _label(caption, f"{name}   /   frame {indexed[image].frame_index}", (12, 21), 0.54)
            rows.append(caption)
            if image in locations:
                rows.append(_patch(array, locations[image]))
            else:
                blank = np.full((342, 350, 3), (36, 30, 26), dtype=np.uint8)
                reason = "Anchor" if image in anchors[name] else "Outside image"
                _label(blank, reason, (92, 170), 0.63)
                rows.append(blank)
        columns.append(np.vstack(rows))
    return np.hstack(columns)
