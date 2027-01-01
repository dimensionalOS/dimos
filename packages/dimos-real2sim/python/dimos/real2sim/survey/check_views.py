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

"""Register reserved camera views against a frozen metric survey, without bundle adjustment."""

from __future__ import annotations

from collections import Counter, defaultdict
from contextlib import closing
import json
from pathlib import Path
import shutil
import sqlite3
from typing import TYPE_CHECKING, Any

import numpy as np
from numpy.typing import NDArray

from dimos.real2sim.survey.alignment import Alignment
from dimos.real2sim.survey.calibration import PhotoSet
from dimos.real2sim.survey.landmarks import CameraView, Pixel, Point
from dimos.real2sim.survey.planes import cameras, sparse_model
from dimos.real2sim.survey.prepare import arc_camera, basis_hashes
from dimos.real2sim.survey.video import Clip, extract_views, load_colmap, sha256, thumbnail

if TYPE_CHECKING:
    import cv2


_REPROJECTION_PX = 3.0


def _descriptors(db: sqlite3.Connection, image_id: int) -> NDArray[np.uint8]:
    # Database.open() in COLMAP changes even an existing file's SQLite header.
    # Read the pinned COLMAP SIFT descriptor table without modifying the fit.
    rows, cols, raw = db.execute(
        "SELECT rows, cols, data FROM descriptors WHERE image_id=?", (image_id,)
    ).fetchone()
    return np.frombuffer(raw, np.uint8).reshape(rows, cols)


def _neighbors(
    timestamps: Point, timestamp: float, distance: Point, count: int
) -> tuple[list[int], list[int]]:
    """Bracket the query with registered views. Fill the remaining slots by appearance."""
    pos = int(np.searchsorted(timestamps, timestamp))
    adjacent = sorted(
        (i for i in (pos - 1, pos) if 0 <= i < len(timestamps)),
        key=lambda i: abs(timestamps[i] - timestamp),
    )[:count]
    others = [int(i) for i in np.argsort(distance) if i not in adjacent]
    return adjacent, (adjacent + others)[:count]


def _track(reference: Any, image: Path, query: NDArray[np.uint8]) -> dict[int, Pixel]:
    """Track triangulated points into the query, checking the return trip to the fit image."""
    import cv2

    points = [p for p in reference.points2D if p.has_point3D()]
    if not points:
        return {}
    source = np.asarray(cv2.imread(str(image), cv2.IMREAD_REDUCED_GRAYSCALE_4), dtype=np.uint8)
    # Work in the same JPEG pyramid level for both frames. OpenCV centres
    # pixels at integer coordinates and COLMAP at half integers.
    scale = np.array([reference.camera.width, reference.camera.height]) / query.shape[1::-1]
    xy = (np.array([p.xy for p in points]) / scale - 0.5).astype(np.float32)
    target, forward, _ = cv2.calcOpticalFlowPyrLK(source, query, xy, np.empty_like(xy))
    back, reverse, _ = cv2.calcOpticalFlowPyrLK(query, source, target, np.empty_like(xy))
    valid = (forward.ravel() != 0) & (reverse.ravel() != 0)
    valid &= np.all((target >= 0) & (target < query.shape[1::-1]), axis=1)
    valid &= np.linalg.norm((back - xy) * scale, axis=1) <= _REPROJECTION_PX
    pixels = (target + 0.5) * scale
    return {points[i].point3D_id: (pixels[i, 0], pixels[i, 1]) for i in np.flatnonzero(valid)}


def _pose(
    pc: Any, camera: Any, xy: Point, xyz: Point, *, descriptors_matched: int | None = None
) -> tuple[CameraView | None, dict[str, Any]]:
    """Fit the query alone and verify the refined pose against the frozen map."""
    import cv2

    options = pc.AbsolutePoseEstimationOptions()
    options.ransac.max_error = _REPROJECTION_PX
    options.ransac.random_seed = 218
    report: dict[str, Any] = {"matches": len(xy), "status": "unregistered"}
    if descriptors_matched is not None:
        report.update(
            descriptors_matched=descriptors_matched, tracked=len(xy) - descriptors_matched
        )
    if len(xy) < 3:
        return None, dict(report, reason="Too few correspondences for PnP")
    estimate = pc.estimate_and_refine_absolute_pose(xy, xyz, camera, options)
    if estimate is None:
        return None, dict(report, reason="PnP failed")
    pose = estimate["cam_from_world"]
    # P3P can return a pose with just three accidental correspondences.
    # Check COLMAP's normal registration criteria on the final projection,
    # including depth. The returned RANSAC mask predates refinement.
    optical = pose * xyz
    visible = optical[:, 2] > 0
    error = np.full(len(xy), np.inf)
    error[visible] = np.linalg.norm(camera.img_from_cam(optical[visible]) - xy[visible], axis=1)
    mapper = pc.IncrementalMapperOptions()
    support = error <= mapper.abs_pose_max_error
    inliers = error <= options.ransac.max_error
    report.update(
        inliers=int(inliers.sum()),
        inlier_limit_px=options.ransac.max_error,
        mapper_inliers=int(support.sum()),
        mapper_inlier_ratio=float(support.mean()),
        mapper_limit_px=mapper.abs_pose_max_error,
    )
    if descriptors_matched is not None:
        # Correspondences stay in insertion order: unique SIFT matches, then flow.
        report["mapper_inliers_by_source"] = {
            "sift": int(support[:descriptors_matched].sum()),
            "flow": int(support[descriptors_matched:].sum()),
        }
    if (
        support.sum() < mapper.abs_pose_min_num_inliers
        or support.mean() < mapper.abs_pose_min_inlier_ratio
    ):
        return None, dict(
            report,
            reason=(
                f"{support.sum()}/{len(xy)} ({support.mean():.1%}) supported. "
                f"COLMAP requires at least {mapper.abs_pose_min_num_inliers} inliers "
                f"and {mapper.abs_pose_min_inlier_ratio:.0%} support within {mapper.abs_pose_max_error:g} px"
            ),
        )
    hull = cv2.convexHull(xy[inliers].astype(np.float32))
    if hull is None or len(hull) < 3:
        return None, dict(report, reason="PnP inliers do not span an image region")
    report.update(
        status="registered",
        median_px=float(np.median(error[inliers])),
        p95_px=float(np.percentile(error[inliers], 95)),
        image_fraction=cv2.contourArea(hull) / (camera.width * camera.height),
    )
    return CameraView(
        center=pose.inverse().translation.tolist(),
        camera_from_world=pose.rotation.matrix().tolist(),
        intrinsics=camera.params.tolist(),
        width=camera.width,
        height=camera.height,
    ), report


def _localize(
    pc: Any,
    image: Path,
    references: list[Any],
    adjacent: list[Any],
    fit_images: Path,
    model: Any,
    database: sqlite3.Connection,
    extractor: Any,
    matcher: cv2.BFMatcher,
) -> tuple[CameraView | None, dict[str, Any]]:
    import cv2

    keypoints, descriptors = extractor.extract_from_uint8_array(
        cv2.imread(str(image), cv2.IMREAD_GRAYSCALE)
    )
    votes: Counter[tuple[int, int]] = Counter()
    sources: dict[int, list[tuple[int, float, float]]] = defaultdict(list)
    evidence: dict[str, dict[str, int]] = {}
    ratio = pc.SiftMatchingOptions().max_ratio
    # A query feature and a triangulated feature must both prefer each other.
    for reference in references:
        tracked = []
        for i, point in enumerate(reference.points2D):
            if point.has_point3D():
                tracked.append((i, point.point3D_id))
                sources[point.point3D_id].append((reference.image_id, *point.xy))
        evidence[reference.name] = {"triangulated_features": len(tracked), "mutual_sift": 0}
        if len(tracked) < 2 or len(keypoints) < 2:
            continue
        features = _descriptors(database, reference.image_id)[[i for i, _ in tracked]]
        reverse = {
            best.queryIdx: best.trainIdx
            for best, other in matcher.knnMatch(features, descriptors.data, k=2)
            if best.distance < ratio * other.distance
        }
        for best, other in matcher.knnMatch(descriptors.data, features, k=2):
            if (
                best.distance < ratio * other.distance
                and reverse.get(best.trainIdx) == best.queryIdx
            ):
                votes[best.queryIdx, tracked[best.trainIdx][1]] += 1
                evidence[reference.name]["mutual_sift"] += 1

    # SIFT and flow can disagree by a fraction of a query pixel. Count each
    # source pixel once even if its orientations have distinct landmark IDs.
    pixels: dict[int, Pixel] = {}
    used_query: set[Pixel] = set()
    used_source: set[tuple[int, float, float]] = set()

    def add(landmark: int, pixel: Pixel) -> None:
        if pixel in used_query or not used_source.isdisjoint(sources[landmark]):
            return
        used_query.add(pixel)
        used_source.update(sources[landmark])
        pixels[landmark] = pixel

    for (idx, landmark), _ in votes.most_common():
        feature = keypoints[idx]
        add(landmark, (feature.x, feature.y))

    # Prefer descriptor consensus, then the closest tracked observations.
    # Never use another query as the source.
    descriptors_matched = len(pixels)
    query = np.asarray(cv2.imread(str(image), cv2.IMREAD_REDUCED_GRAYSCALE_4), dtype=np.uint8)
    for reference in adjacent:
        before = len(pixels)
        for landmark, pixel in _track(reference, fit_images / reference.name, query).items():
            add(landmark, pixel)
        evidence[reference.name]["flow_added"] = len(pixels) - before
    xy = np.array(list(pixels.values()))
    xyz = np.array([model.point3D(k).xyz for k in pixels])
    view, report = _pose(pc, references[0].camera, xy, xyz, descriptors_matched=descriptors_matched)
    report.update(
        references=[r.name for r in references],
        adjacent=[r.name for r in adjacent],
        reference_matches=evidence,
    )
    if len(adjacent) == 2:
        bracket = {r.image_id for r in adjacent}
        report["adjacent_shared_tracks"] = sum(
            bracket <= {image_id for image_id, _, _ in observations}
            for observations in sources.values()
        )
    return view, report


def check_views(
    video: Path,
    survey: Path,
    output: Path,
    *,
    capture: Path | None = None,
    neighbors: int = 6,
) -> dict[str, Any]:
    """Localize the previously excluded intervals. Return every failure alongside the poses.

    Each query uses fit images only. The known lens, 3D tracks, fit poses and
    metric similarity are fixed. Keep this output out of further authoring.
    """
    import cv2

    folder = capture or survey / "capture"
    fit = Clip.model_validate_json((folder / "clip.json").read_bytes())
    if not fit.excluded:
        raise ValueError("No reserved intervals. Supply --exclude before registering the video.")
    manifest = survey / "survey.json"
    if not manifest.is_file():
        raise ValueError("Expected survey.json from prepare or prepare-video")
    source = json.loads(manifest.read_bytes())
    if "photos_sha256" not in source:
        raise ValueError("Use prepare-video to turn landmark measurements into a frozen survey")
    photos = PhotoSet.load(folder, survey / "photos.json")
    photos.frames(folder)
    reconstruction = cameras(folder)
    if (
        sha256(survey / "photos.json") != source["photos_sha256"]
        or basis_hashes(folder, reconstruction.model_id) != source["basis_sha256"]
    ):
        raise ValueError("Frozen camera fit or triangulation changed")
    alignment = source["alignment"]
    key = "world_from_sfm" if "world_from_sfm" in alignment else "lidar_from_sfm"
    transform = Alignment.model_validate(alignment[key])
    output.mkdir(parents=True, exist_ok=False)
    target = output / "capture"
    reserved = extract_views(
        video,
        target,
        hz=fit.requested_hz,
        max_size=max(fit.width, fit.height),
        include=fit.excluded,
    )
    if reserved.sha256 != fit.sha256:
        raise ValueError("The review needs the original video used for the fit")
    fit_bytes = {frame.sha256 for frame in fit.frames}
    if any(frame.sha256 in fit_bytes for frame in reserved.frames):
        raise ValueError("A reserved frame repeats a fit image")

    pc = load_colmap()
    model = sparse_model(folder, reconstruction, photos.fit)
    rejected = reconstruction.views.keys() - set(photos.fit)
    times = {f.image: f.timestamp_s for f in fit.frames}
    registered = sorted(
        (model.image(i) for i in model.reg_image_ids()), key=lambda im: times[im.name]
    )
    timestamps = np.array([times[im.name] for im in registered])
    thumbnails = np.stack([thumbnail(folder / "images" / im.name) for im in registered])
    extractor = pc.FeatureExtractor.create(device=pc.Device.cpu)
    matcher = cv2.BFMatcher(cv2.NORM_L2)
    checks: dict[str, CameraView] = {}
    results: dict[str, Any] = {}
    uri = (folder / "features.db").resolve().as_uri() + "?mode=ro&immutable=1"
    with closing(sqlite3.connect(uri, uri=True)) as db:
        for frame in reserved.frames:
            image = target / "images" / frame.image
            distance = np.linalg.norm(thumbnails - thumbnail(image), axis=1)
            adjacent, refs = _neighbors(timestamps, frame.timestamp_s, distance, neighbors)
            view, results[frame.image] = _localize(
                pc,
                image,
                [registered[i] for i in refs],
                [registered[i] for i in adjacent],
                folder / "images",
                model,
                db,
                extractor,
                matcher,
            )
            results[frame.image]["sharpness"] = frame.sharpness
            if view is not None:
                checks[frame.image] = arc_camera(
                    transform.camera(view), frame.frame_index, alignment.get("arcs", [])
                )

    # A review folder also contains the fit views for stereo comparisons.
    for frame in fit.frames:
        shutil.copyfile(folder / "images" / frame.image, target / "images" / frame.image)
    shutil.copyfile(folder / "cameras.json", target / "cameras.json")
    clip = fit.model_copy(
        update={
            "frames": tuple(sorted((*fit.frames, *reserved.frames), key=lambda f: f.frame_index)),
            "excluded": (),
        }
    )
    (target / "clip.json").write_text(clip.model_dump_json(indent=2))
    reviewed = PhotoSet(
        clip_sha256=sha256(target / "clip.json"),
        camera_sha256=photos.camera_sha256,
        frame=photos.frame,
        views=photos.views | checks,
        fit=photos.fit,
        check=tuple(checks),
    )
    (output / "photos.json").write_text(reviewed.model_dump_json(indent=2) + "\n")
    report = dict(
        survey_sha256=sha256(manifest),
        photos_sha256=sha256(output / "photos.json"),
        rejected_references=sorted(rejected),
        fit_references=len(registered),
        reserved=fit.excluded,
        registered=len(checks),
        requested=len(reserved.frames),
        views=results,
    )
    (output / "registration.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    return report
