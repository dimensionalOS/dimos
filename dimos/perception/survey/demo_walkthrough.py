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


"""Generate textured, unmarked phone fixtures. Only the clip goes to reconstruction."""

import argparse
import json
from pathlib import Path
from typing import Any

import av
import cv2
import numpy as np
from numpy.typing import NDArray

from dimos.perception.survey.landmarks import CameraView, Review
from dimos.perception.survey.planes import Draft
from dimos.perception.survey.room import RoomPlan
from dimos.perception.survey.video import sha256

Array = NDArray[np.float64]


def walkthrough(folder: Path, layout: str) -> None:
    folder.mkdir(parents=True, exist_ok=False)
    surfaces = {
        "pickup": (-1.05, 0.1, 1.36, 0.86, 0.0, 0.74),
        "drop": (1.0, 0.4, 1.12, 0.8, 0.0, 0.87),
        "parcel": (-0.91, -0.02, 0.42, 0.3, 0.74, 1.02),
    }
    if layout == "b":
        surfaces = {
            "pickup": (0.94, 0.32, 1.18, 0.9, 0.0, 0.82),
            "drop": (-0.85, 0.06, 1.26, 0.74, 0.0, 0.70),
            "parcel": (0.78, 0.3, 0.36, 0.32, 0.82, 1.06),
        }
    if layout == "c":
        surfaces = {
            "pickup": (-0.83, 0.42, 1.20, 0.86, 0.0, 0.79),
            "drop": (0.88, 0.1, 1.36, 0.82, 0.0, 0.68),
            "parcel": (-0.96, 0.29, 0.45, 0.32, 0.79, 1.09),
        }
    if layout == "d":
        surfaces = {
            "pickup": (0.91, 0.18, 1.31, 0.94, 0.0, 0.71),
            "drop": (-0.94, 0.37, 1.09, 0.85, 0.0, 0.86),
            "parcel": (1.02, 0.1, 0.44, 0.34, 0.71, 1.0),
        }
    rng = np.random.default_rng({"a": 42, "b": 43, "c": 2517, "d": 6618}[layout])
    faces: list[tuple[Array, NDArray[np.uint8]]] = []
    landmarks: dict[str, Array] = {}

    def face(vertices: Array, bgr: tuple[int, int, int]) -> None:
        w, h = (np.maximum(12, np.linalg.norm(vertices[[1, 3]] - vertices[0], axis=1) * 80)).astype(
            int
        )
        noise = rng.normal(0, 32, (h, w)).astype(np.float32)
        pixels = np.clip(noise[:, :, None] + bgr, 0, 255).astype(np.uint8)
        tex = cv2.resize(pixels, (w * 5, h * 5), interpolation=cv2.INTER_CUBIC)
        faces.append((vertices, np.asarray(tex, dtype=np.uint8)))

    face(np.array([[-4, -3, 0], [4, -3, 0], [4, 2, 0], [-4, 2, 0]], float), (113, 121, 125))
    face(np.array([[-4, 2, 0], [4, 2, 0], [4, 2, 3], [-4, 2, 3]], float), (170, 167, 168))
    for name, (x, y, w, d, z, top) in surfaces.items():
        upper = np.array([[-1, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0]]) * [w / 2, d / 2, 0] + [
            x,
            y,
            top,
        ]
        lower = upper - [0, 0, top - z]
        landmarks.update({f"{name}_{i}": pt for i, pt in enumerate(upper)})
        for i, j in [(0, 1), (1, 2), (2, 3), (3, 0)]:
            face(np.array([lower[i], lower[j], upper[j], upper[i]]), (85, 99, 130))
        face(upper, (55, 115, 209) if name == "parcel" else (104, 152, 106))
    observations: dict[str, dict[str, list[float]]] = {}
    with av.open(str(folder / "walk.mp4"), "w") as stream:
        channel = stream.add_stream("libx264", rate=4)
        channel.width, channel.height = 1152, 768
        channel.pix_fmt = "yuv420p"
        channel.options = {"crf": "13"}
        for index, t in enumerate(np.linspace(-1, 1, 22 if layout == "c" else 26)):
            eye = np.array([t * 1.65, -3 + 0.46 * t * t, 2.25 + 0.22 * np.cos(4 * t)])
            if layout == "c":
                eye += np.array([0.14, -0.17, 0.23 * t])
            forward = np.array([0, 0.12, 0.63]) - eye
            forward /= np.linalg.norm(forward)
            right = np.cross(forward, [0, 0, 1])
            right /= np.linalg.norm(right)
            camera = CameraView(
                center=eye.tolist(),
                camera_from_world=np.stack([right, np.cross(forward, right), forward]).tolist(),
                intrinsics=(805, 576, 384, 0),
                width=1152,
                height=768,
            )
            rgb = np.zeros((768, 1152, 3), np.uint8)
            depth = np.full((768, 1152), np.inf)
            # Project every textured plane, z-buffer each pixel in the original lens.
            for corners, texture in faces:
                optical = (corners - eye) @ np.asarray(camera.camera_from_world).T
                h, w = texture.shape[:2]
                source = np.array(
                    [[0, 0], [w - 1, 0], [w - 1, h - 1], [0, h - 1]], dtype=np.float32
                )
                dest = optical @ np.array([[805, 0, 0], [0, 805, 0], [576, 384, 1]])
                project = cv2.getPerspectiveTransform(
                    source, (dest[:, :2] / dest[:, 2:] - 0.5).astype(np.float32)
                )
                transform = np.linalg.inv(project)
                transform /= (
                    transform[2] @ np.array([*(dest[0, :2] / dest[0, 2] - 0.5), 1]) * optical[0, 2]
                )
                rows, cols = np.ogrid[:768, :1152]
                line = transform[2]
                inv = line[0] * cols + line[1] * rows + line[2]
                positive = inv > 1e-6
                distance = 1 / np.maximum(inv, 1e-6)
                mask = (
                    cv2.warpPerspective(
                        np.full((h, w), 255, np.uint8),
                        project,
                        (1152, 768),
                        flags=cv2.INTER_NEAREST,
                    )
                    > 0
                )
                keep = mask & positive & (distance < depth)
                if keep.any():
                    image = cv2.warpPerspective(
                        texture, project, (1152, 768), borderMode=cv2.BORDER_REPLICATE
                    )
                    rgb[keep] = image[keep]
                    depth[keep] = distance[keep]
            frame = f"frame_{index:08d}.jpg"
            observations[frame] = {
                name: camera.project(point).tolist()
                for name, point in landmarks.items()
                if 0 <= (u := int(camera.project(point)[0])) < 1152
                and 0 <= (v := int(camera.project(point)[1])) < 768
                and depth[v, u] >= (point - eye) @ forward - 0.025
            }
            stream.mux(channel.encode(av.VideoFrame.from_ndarray(rgb, format="bgr24")))
        stream.mux(channel.encode())
    (folder / "truth.json").write_text(
        json.dumps({"surfaces": surfaces, "observations": observations})
    )


def annotate(folder: Path) -> None:
    """Supply role names, scale and independent checks after RGB fitting."""
    truth = json.loads((folder / "truth.json").read_text())
    survey = folder / "survey"
    draft = Draft.model_validate_json((survey / "draft.json").read_bytes())
    views = truth["observations"]
    surfaces = truth["surfaces"]
    names = sorted(
        (k for k, p in draft.patches.items() if p.kind == "horizontal"),
        key=lambda k: draft.patches[k].center[2],
    )
    if len(names) != 3:
        raise ValueError(f"Expected two supports and one parcel, found {names}")
    # In these fixtures the parcel is the highest top. Bind to its closest
    # support using only the draft, before reading any reference dimensions.
    center = np.array(draft.patches[names[-1]].center[:2])
    source = min(names[:2], key=lambda key: np.linalg.norm(center - draft.patches[key].center[:2]))
    by_height = ["pickup" if key == source else "drop" for key in names[:2]] + ["parcel"]
    # Supply two lengths and reserved checks from fixture metadata.
    # Every corner used for fitting comes from RGB.
    observations = {}
    suggestions = json.loads((survey / "suggestions.json").read_text())["observations"]
    for k, patch in zip(by_height, names, strict=True):
        for i in range(4):
            track = suggestions.get(f"{patch}_{i}", {})
            if len(track) < 3:
                raise ValueError(
                    f"{patch}_{i} lacks a usable RGB track. Inspect the development views"
                )
            observations[f"{k}_{i}"] = track
    checks: dict[str, dict[str, list[int]]] = {}
    for image in draft.check_images:
        for key, (x, y) in views[image].items():
            if 4 < x < 1148 and 4 < y < 764:
                checks.setdefault(image, {})[key] = [round(x), round(y)]
    review = Review.model_validate(
        dict(
            camera_sha256=sha256(survey / "cameras.json"),
            observations=observations,
            image_checks=checks,
            references=[
                dict(
                    start="pickup_0",
                    end="pickup_1",
                    length_m=surfaces["pickup"][2],
                    source="Fixture pickup width",
                )
            ],
            checks=[
                dict(
                    start="drop_0",
                    end="drop_1",
                    length_m=surfaces["drop"][2],
                    source="Reserved fixture width",
                )
            ],
        )
    )
    (survey / "review.json").write_text(review.model_dump_json(indent=2))
    entities: dict[str, dict[str, Any]] = {
        k: dict(patch=patch, corners=[f"{k}_{j}" for j in range(4)])
        for k, patch in zip(by_height, names, strict=True)
    }
    entities["parcel"].update(support="pickup", mass_kg=0.6)
    entities["back"] = dict(
        patch=max(
            (k for k, p in draft.patches.items() if p.kind == "vertical"),
            key=lambda k: draft.patches[k].tracks,
        ),
        wall_thickness_m=0.08,
    )
    plan = RoomPlan.model_validate(
        dict(
            draft_sha256=sha256(survey / "draft.json"),
            review_sha256=sha256(survey / "review.json"),
            entities=entities,
            roles=dict(
                item="parcel",
                item_name="Parcel",
                source="pickup",
                source_name="Pickup bench",
                destination="drop",
            ),
            approach_xy_m=[[-1.2, -0.33], [1.1, -0.33]],
            envelope_m=[0.4, 0.46, 1.35],
            uncertainty_m=0.012,
            assumptions="Reviewed empty strip. Solid rectangular plinths. Assumed mass, default friction and wall thickness.",
            omissions=[
                "Beyond visible floor and wall extents, unseen sides, hidden spaces and textures."
            ],
        )
    )
    (folder / "plan.json").write_text(plan.model_dump_json(indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("action", choices=("render", "annotate"))
    parser.add_argument("--layout", choices=("a", "b", "c", "d"), required=True)
    args = parser.parse_args()
    if args.action == "annotate":
        annotate(args.folder / args.layout)
    else:
        walkthrough(args.folder / args.layout, args.layout)
