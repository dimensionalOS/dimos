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

"""Offline COLMAP preparation of a static, single-lens walkthrough.

This step produces image evidence and camera poses up to a similarity. It
does not assign metres, fabricate depth or install anything on the robot.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from contextlib import closing
import hashlib
import importlib
from pathlib import Path
import shutil
import sqlite3
from typing import TYPE_CHECKING, Literal

import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, ConfigDict, Field

from dimos.manipulation.grasping.tote import TableFixture
from dimos.perception.fiducial.marker_pose import create_aruco_detector
from dimos.perception.fiducial.registration import CameraIntrinsics
from dimos.perception.survey.landmarks import (
    CameraView,
    MetricLength,
    MetricSurvey,
    Pixel,
    Reconstruction,
    Review,
    measure,
    review_regions,
)
from dimos.perception.survey.tabletop import (
    DELIVERY,
    RIM,
    TABLE,
    TableProjection,
    fit_table,
    project_fixture,
)

if TYPE_CHECKING:
    import av
    import cv2
else:
    import lazy_loader

    av = lazy_loader.load("av")
    cv2 = lazy_loader.load("cv2")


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
    intrinsics: CameraIntrinsics | None = None,
) -> Clip:
    """Keep the sharpest image per time interval with its original presentation time."""
    if not 0 < hz <= 12 or (max_size != 0 and not 320 <= max_size <= 4096):
        raise ValueError("Check extraction rate and maximum image dimension")
    if any(start < 0 or end < start for start, end in (*exclude, *include)):
        raise ValueError("Expected inclusive nonnegative frame intervals")
    images = folder / "images"
    images.mkdir(parents=True, exist_ok=False)
    selected: list[VideoFrame] = []
    first: float | None = None
    last: float | None = None
    geometry: tuple[int, int, int] | None = None
    best: VideoFrame | None = None
    bucket = -1
    jpeg = b""
    with av.open(str(video)) as container:
        if not container.streams.video:
            raise ValueError("No video track")
        for index, frame in enumerate(container.decode(video=0)):
            if frame.time is None or (last is not None and frame.time <= last):
                raise ValueError("Video requires increasing presentation timestamps")
            last = float(frame.time)
            if first is None:
                first = last
            if any(start <= index <= end for start, end in exclude):
                continue
            if include and not any(start <= index <= end for start, end in include):
                continue
            slot = int((last - first) * hz)
            if slot != bucket:
                if best is not None:
                    (images / best.image).write_bytes(jpeg)
                    selected.append(best)
                best, bucket = None, slot
            rotation = frame.rotation
            current = (frame.width, frame.height, rotation)
            if geometry is None:
                geometry = current
            if geometry != current or rotation % 90:
                raise ValueError("Expected fixed resolution and a constant right-angle rotation")
            bgr = np.asarray(frame.to_ndarray(format="bgr24"), dtype=np.uint8)
            scale = max_size / max(frame.width, frame.height) if max_size else 1.0
            if scale < 1:
                bgr = np.asarray(
                    cv2.resize(bgr, (0, 0), fx=scale, fy=scale, interpolation=cv2.INTER_AREA),
                    dtype=np.uint8,
                )
            bgr = np.rot90(bgr, k=rotation // 90)
            height, width = bgr.shape[:2]
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            sharpness = float(cv2.Laplacian(gray, cv2.CV_32F).var())
            if best is not None and sharpness <= best.sharpness:
                continue
            ok, data = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 96])
            if not ok:
                raise ValueError("Could not encode the selected frame")
            jpeg = data.tobytes()
            best = VideoFrame(
                image=f"frame_{index:08d}.jpg",
                frame_index=index,
                sha256=hashlib.sha256(jpeg).hexdigest(),
                timestamp_s=last,
                sharpness=sharpness,
            )
    if best is None or geometry is None:
        raise ValueError("Video contained no frames")
    (images / best.image).write_bytes(jpeg)
    selected.append(best)
    clip = Clip(
        sha256=sha256(video),
        frames=tuple(selected),
        width=width,
        height=height,
        rotation_deg=geometry[2],
        requested_hz=hz,
        excluded=exclude,
        intrinsics=intrinsics,
    )
    (folder / "clip.json").write_text(clip.model_dump_json(indent=2))
    return clip


def thumbnail(path: Path) -> NDArray[np.float64]:
    """Low-cost proposal for choosing spatially similar frames before SIFT matching."""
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
    pc = importlib.import_module("pycolmap")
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
        for i, first in enumerate(names):
            for j in range(i):
                second = names[j]
                if (first in known) != (second in known) and (
                    i - j <= window or j % stride == 1 % stride
                ):
                    stream.write(f"{first} {second}\n")
    pc = importlib.import_module("pycolmap")
    pc.match_image_pairs(
        database,
        matching_options=pc.FeatureMatchingOptions(num_threads=threads, guided_matching=True),
        pairing_options=pc.ImportedPairingOptions(match_list_path=path, block_size=300),
        device=pc.Device.cpu,
    )
    (output / "sparse").mkdir()
    return _solve(output, clip, threads, True)


def _solve(folder: Path, clip: Clip, threads: int, retry: bool) -> Reconstruction:
    pc = importlib.import_module("pycolmap")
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
    solution.check()
    return solution


def _label(tile: NDArray[np.uint8], text: str, origin: tuple[int, int], size: float = 0.36) -> None:
    cv2.putText(tile, text, origin, cv2.FONT_HERSHEY_SIMPLEX, size, (205, 228, 237), 1, cv2.LINE_AA)


def _patch(frame: cv2.typing.MatLike, center: tuple[int, int]) -> NDArray[np.uint8]:
    """Enlarge a local image crop with absolute pixel rulers in the margins."""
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
) -> Review:
    """Draft the normal landmark review for a walkaround with labelled ArUco centres.

    Select held-out images before detection. Never impute unseen centres
    with projected points, estimate scale from tag area or overwrite a review.
    """
    if len(set(labels.values())) != len(labels) or any(
        type(i) is not int or not 0 <= i < 50 for i in labels
    ):
        raise ValueError("Use distinct landmark names and integer DICT_4X4_50 IDs")
    if not checks:
        raise ValueError("Provide at least one independent check length")
    digest = sha256(folder / "cameras.json")
    model, indexed = _review_frames(folder, list(check_views), set())
    if model.views.keys() - indexed.keys():
        raise ValueError("Unrecognized frame in camera solution")
    detector = create_aruco_detector("DICT_4X4_50")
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


def _checked_layout(folder: Path, fixture: TableFixture) -> MetricSurvey:
    survey = measure(folder)
    source = folder / "survey.json"
    if (
        MetricSurvey.model_validate_json(source.read_bytes()) != survey
        or fit_table(
            source,
            clear_interval_m=fixture.clear_interval_m,
            clear_depth_m=fixture.clear_depth_m,
            review=fixture.review,
            obstacles_m={box.landmark: box.size_m for box in fixture.obstacles},
            delivery_name=fixture.delivery.name if fixture.delivery else None,
            delivery_depth_m=fixture.delivery.reviewed_depth_m if fixture.delivery else None,
            crossing_review=fixture.delivery.review if fixture.delivery else "",
            roles=fixture.roles,
            tote_m=fixture.tote_m,
        )
        != fixture
    ):
        raise ValueError("The simulation fixture must match the checked survey")
    return survey


def _proxy_errors(projected: TableProjection, checks: dict[str, Pixel]) -> dict[str, float]:
    # Compare the silhouette of the actual fitted proxy with independent marks.
    # A landmark can triangulate accurately while the rigid shape is wrong.
    points = dict(zip(TABLE, projected.table, strict=True))
    points.update(zip(RIM, projected.rim, strict=True))
    if projected.delivery is not None:
        points.update(zip(DELIVERY[:4], projected.delivery, strict=True))
    errors = {}
    for name, pixel in checks.items():
        if name in points:
            errors[name] = float(np.linalg.norm(points[name] - pixel))
        elif name in DELIVERY[:4]:
            raise ValueError("The fitted destination is invisible in a labelled check view")
    return errors


def verify_fixture(
    folder: Path, fixture: TableFixture, *, max_error_px: float
) -> dict[str, dict[str, float]]:
    """Check proxy corners against reserved annotations before admitting a scene.

    Require coverage of each observed corner. A measured rear edge, landing
    centre, clearance, floor, contact surfaces and obstacle depths need their
    own dimensional or physical checks.
    """
    if not 0 < max_error_px < float("inf"):
        raise ValueError("Specify a finite positive pixel tolerance")
    survey = _checked_layout(folder, fixture)
    review = Review.model_validate_json((folder / "review.json").read_bytes())
    sources = set(review.image_checks).union(*review.observations.values())
    model, indexed = _review_frames(folder, list(review.image_checks), sources)
    missing = set(TABLE + RIM)
    if fixture.delivery:
        missing.update(set(DELIVERY[:4]) & survey.landmarks.keys())
    result = {}
    for image, checks in review.image_checks.items():
        camera = model.views[image]
        _frame_pixels(folder, indexed[image], camera)
        errors = _proxy_errors(project_fixture(survey, fixture, camera), checks)
        for name, error in errors.items():
            if not error <= max_error_px:
                raise ValueError(
                    f"Proxy corner {name} misses {image} by {error:.2f} px, limit {max_error_px} px"
                )
            missing.discard(name)
        if errors:
            result[image] = errors
    if missing:
        raise ValueError(f"Missing independent proxy checks for {sorted(missing)}")
    return result


def review_table(folder: Path, image: str, fixture: TableFixture) -> NDArray[np.uint8]:
    """Draw the simulated geometry on a checked image excluded from the landmark fit."""
    survey = _checked_layout(folder, fixture)
    if image not in survey.image_errors_px:
        raise ValueError(f"{image} needs an independent image check")
    review = Review.model_validate_json((folder / "review.json").read_bytes())
    sources = set(review.image_checks).union(*review.observations.values())
    model, indexed = _review_frames(folder, [image], sources)
    camera = model.views[image]
    frame = _frame_pixels(folder, indexed[image], camera)
    projection = project_fixture(survey, fixture, camera)
    legend = np.full((86, frame.shape[1], 3), (36, 27, 16), dtype=np.uint8)
    maximum = max(survey.image_errors_px[image].values())
    errors = _proxy_errors(projection, review.image_checks[image])
    proxy = f"{max(errors.values()):.1f} px" if errors else "unobserved"
    _label(
        legend,
        f"Frame {indexed[image].frame_index}   /   Points {maximum:.1f} px   /   Proxy {proxy}",
        (20, 32),
        0.62,
    )
    for col, (name, polygon, color) in enumerate(
        (
            ("Table", projection.table, (213, 224, 122)),
            ("Simulated rim", projection.rim, (254, 192, 111)),
            ("Reviewed centres", projection.patch, (72, 196, 255)),
        )
    ):
        # OpenCV draws on integer pixel centres, COLMAP on half-integers.
        xy = np.rint((polygon - 0.5) * 16).astype(np.int32)
        cv2.polylines(frame, [xy], True, (34, 25, 16), 4, cv2.LINE_AA, shift=4)
        cv2.polylines(frame, [xy], True, color, 2, cv2.LINE_AA, shift=4)
        x = 20 + col * min(235, frame.shape[1] // 3)
        cv2.line(legend, (x, 61), (x + 23, 61), color, 3, cv2.LINE_AA)
        _label(legend, name, (x + 33, 67), 0.53)
    if fixture.delivery:
        if projection.landing is None:
            _label(legend, "Landing outside view", (frame.shape[1] - 223, 32), 0.5)
        for outline, label in (
            (projection.delivery, "Destination"),
            (projection.landing, "Landing"),
        ):
            if outline is None:
                continue
            xy = np.rint((outline - 0.5) * 16).astype(np.int32)
            cv2.polylines(frame, [xy], True, (34, 25, 16), 4, cv2.LINE_AA, shift=4)
            cv2.polylines(frame, [xy], True, (125, 245, 147), 2, cv2.LINE_AA, shift=4)
            x, y = np.min(outline, axis=0)
            _label(frame, label, (max(0, int(x)), max(16, int(y) - 9)), 0.51)
    for label, faces in projection.obstacles.items():
        edges = np.rint((faces - 0.5) * 16).astype(np.int32)
        lines = [*edges, *edges.transpose(1, 0, 2).copy()]
        cv2.polylines(frame, lines, True, (34, 25, 16), 4, cv2.LINE_AA, shift=4)
        cv2.polylines(frame, lines, True, (82, 103, 255), 2, cv2.LINE_AA, shift=4)
        x, y = np.min(faces, axis=(0, 1))
        _label(frame, f"Keep clear / {label}", (max(0, int(x)), max(16, int(y) - 9)), 0.51)
    return np.vstack([legend, frame])
