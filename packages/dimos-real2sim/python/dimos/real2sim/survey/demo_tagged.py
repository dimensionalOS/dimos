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


"""Generate a small calibrated workbench movie and separate truth for an offline evaluator."""

from __future__ import annotations

import json
from pathlib import Path

import av
import numpy as np

from dimos.real2sim.survey.calibration import Anchors


def fixture(folder: Path, truth: Path, seed: int) -> None:
    """Supply only folder to the author. All dimensions below are in metres."""
    import cv2

    folder.mkdir()
    rng = np.random.default_rng(seed)
    top = float(rng.uniform(0.31, 0.52))
    width = float(rng.uniform(0.15, 0.26))
    angle = float(rng.uniform(-0.35, 0.35))
    c, s = np.cos(angle), np.sin(angle)
    rot = np.array([[c, -s], [s, c]])
    centre = np.array([rng.uniform(0.49, 0.69), rng.uniform(0.40, 0.54)])
    origin = np.r_[centre, top]
    truth.write_text(json.dumps(dict(width=width, position=origin.tolist(), yaw=angle)))
    anchors = Anchors(
        family="DICT_APRILTAG_36h11",
        reference=1,
        verify=2,
        width_m=0.14,
        verify_width_m=0.14,
        others=(3, 4, 5),
    )
    (folder / "anchors.json").write_text(anchors.model_dump_json())
    # Two floor targets, one on the support, the remaining pair on the lip.
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    faces = []

    def plane(
        x: float, y: float, z: float, w: float, h: float, marker: int = 0, yaw: float = 0
    ) -> None:
        vertices = np.array([[-w, h], [w, h], [w, -h], [-w, -h]]) / 2
        corners = vertices @ np.array([[np.cos(yaw), np.sin(yaw)], [-np.sin(yaw), np.cos(yaw)]]) + [
            x,
            y,
        ]
        if marker:
            pixels = np.pad(
                cv2.aruco.generateImageMarker(dictionary, marker, 280), 40, constant_values=255
            )
        else:
            # A coarse pattern gives the planes distinct features without flooding
            # COLMAP's pairwise matches with high-frequency noise.
            grain_m = 0.05
            shape = (round(h / grain_m), round(w / grain_m))
            pixels = rng.integers(30, 225, shape, dtype=np.uint8)
        faces.append((np.column_stack((corners, np.full(4, z))), pixels))

    plane(0.45, 0.5, 0, 3.8, 3.2)
    plane(0, 0, 0, 0.18, 0.18, 1)
    plane(1.05, 0, 0, 0.18, 0.18, 2)
    plane(centre[0], centre[1], top, 1.12, 0.62)
    label = centre + rot @ np.array([0.0, -0.19])
    plane(label[0], label[1], top, 0.18, 0.18, 3, yaw=angle)
    for sign, tag in ((-1, 4), (1, 5)):
        lip = centre + rot @ np.array([sign * (width / 2 + 0.09), 0.0])
        plane(
            lip[0],
            lip[1],
            top + 0.12,
            0.18,
            0.18,
            tag,
            yaw=angle,
        )
    with av.open(str(folder / "walk.mp4"), "w") as stream:
        channel = stream.add_stream("libx264", rate=4)
        channel.width, channel.height = 1152, 768
        channel.pix_fmt = "yuv420p"
        channel.options = {"crf": "12"}
        for t in np.linspace(-1, 1, 20):
            eye = np.array([0.50 + 1.12 * t, -0.9 + 0.38 * t**2, 1.85 + 0.22 * np.cos(5 * t)])
            z = np.array([0.50, 0.27, 0.25]) - eye
            z /= np.linalg.norm(z)
            x = np.cross(z, [0, 0, 1])
            x /= np.linalg.norm(x)
            axes = np.array([x, np.cross(z, x), z])
            image = np.zeros((768, 1152), dtype=np.uint8)
            for points, tex in faces:
                local = (points - eye) @ axes.T
                dst = local[:, :2] / local[:, 2:] * 1010 + [575.5, 383.5]
                h, w = tex.shape
                src = np.array([[0, 0], [w, 0], [w, h], [0, h]], np.float32) - 0.5
                transform = cv2.getPerspectiveTransform(src, dst.astype(np.float32))
                cv2.warpPerspective(
                    tex, transform, (1152, 768), dst=image, borderMode=cv2.BORDER_TRANSPARENT
                )
            frame = av.VideoFrame.from_ndarray(image, format="gray")
            for packet in channel.encode(frame):
                stream.mux(packet)
        for packet in channel.encode():
            stream.mux(packet)
