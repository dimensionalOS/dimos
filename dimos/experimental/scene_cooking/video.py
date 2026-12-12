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

import hashlib
from pathlib import Path
from typing import Literal

import av
import cv2
import numpy as np
import pycolmap as pc
from pydantic import BaseModel, ConfigDict, Field

from dimos.experimental.scene_cooking.landmarks import CameraView, Reconstruction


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
    timestamp_source: Literal["video_pts"] = "video_pts"


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def extract_views(video: Path, folder: Path, *, hz: float = 3.0, max_size: int = 1600) -> Clip:
    """Keep the sharpest image per time interval with its original presentation time."""
    if not 0 < hz <= 12 or not 320 <= max_size <= 4096:
        raise ValueError("Check extraction rate and maximum image dimension")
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
            scale = min(1.0, max_size / max(frame.width, frame.height))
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
    )
    (folder / "clip.json").write_text(clip.model_dump_json(indent=2))
    return clip


def reconstruct(folder: Path, *, threads: int = 4) -> Reconstruction:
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
    sparse = folder / "sparse"
    sparse.mkdir()
    extraction = pc.FeatureExtractionOptions(num_threads=threads)
    extraction.sift.max_num_features = 8192
    pc.extract_features(
        database,
        images,
        image_names=names,
        camera_mode=pc.CameraMode.SINGLE,
        reader_options=pc.ImageReaderOptions(camera_model="SIMPLE_RADIAL"),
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
    options = pc.IncrementalPipelineOptions(num_threads=threads, random_seed=42, min_model_size=6)
    options.mapper.init_min_tri_angle = 10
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
        total_views=len(names),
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
