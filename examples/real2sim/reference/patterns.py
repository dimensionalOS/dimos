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

"""Seeded test patterns for the independent Blender camera."""

from pathlib import Path

import cv2
import numpy as np

folder = Path.cwd() / "reference"
folder.mkdir()
rng = np.random.default_rng(888)


def write(name: str, rgb: np.ndarray) -> None:
    if not cv2.imwrite(str(folder / name), np.clip(rgb, 0, 255).astype(np.uint8)[:, :, ::-1]):
        raise OSError(name)


def field(width: int, height: int) -> np.ndarray:
    return cv2.resize(
        rng.normal(size=(height, width)).astype(np.float32),
        (2048, 1280),
        interpolation=cv2.INTER_CUBIC,
    )


for mid in (4, 9):
    code = cv2.aruco.generateImageMarker(
        cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), mid, 600
    )
    cv2.imwrite(str(folder / f"tag{mid}.png"), np.pad(code, 72, constant_values=255))

y, x = np.mgrid[:1280, :2048]
grain = field(5, 6) * 6 + field(28, 48) * 1.5
lines = 2 * np.pi * (y + grain + 3 * np.sin(x / 300)) / 14
wood = (
    4 * np.sin(lines)
    + 4 * np.sin(2 * lines)
    + field(8, 160) * 6
    + field(64, 660) * 5
    + field(940, 570) * 4
)
for j in range(8):
    sl = slice(j * 160, (j + 1) * 160)
    wood[sl] += rng.uniform(-11, 10)
    wood[j * 160, :] -= 36
wood += field(100, 64) * 4
for _ in range(280):
    u, v = rng.integers(15, [2030, 1260])
    cv2.ellipse(
        wood,
        (int(u), int(v)),
        (int(rng.integers(1, 10)), 2),
        0,
        0,
        360,
        float(rng.uniform(-45, -10)),
        -1,
    )
write("ash.jpg", wood[:, :, None] * [0.71, 1.0, 1.06] + [200, 157, 108])
cement = field(6, 5) * 5 + field(45, 32) * 6 + field(466, 256) * 5 + field(1200, 1100) * 10
for u in range(0, 2048, 512):
    cement[:, u : u + 3] -= 30
for v in range(0, 1280, 512):
    cement[v : v + 3] -= 30
write("floor.jpg", cement[:, :, None] + [149, 151, 143])
wall = (field(6, 5) * 3 + field(118, 70) * 4 + field(880, 600) * 8)[:, :, None] + [197, 206, 198]
write("paint.jpg", wall)
# A printed calibration panel provides texture at a second depth.
panel = np.ones((768, 1456, 3), dtype=np.float32) * [22, 67, 73]
ivory = (240, 235, 213)
for u in range(44, 1420, 64):
    for v in range(42, 742, 64):
        cv2.circle(panel, (u, v), 9, (12, 35, 38), -1)
        cv2.circle(panel, (u, v), 8, (146, 175, 161), 2)
cv2.rectangle(panel, (140, 96), (1300, 670), (30, 82, 87), -1)
cv2.putText(panel, "04", (199, 481), cv2.FONT_HERSHEY_DUPLEX, 10, ivory, 18, cv2.LINE_AA)
cv2.putText(panel, "ASSEMBLY", (690, 358), cv2.FONT_HERSHEY_DUPLEX, 2.1, ivory, 4, cv2.LINE_AA)
cv2.putText(
    panel, "B E N C H", (692, 463), cv2.FONT_HERSHEY_DUPLEX, 1.68, (153, 201, 184), 3, cv2.LINE_AA
)
for i, u in enumerate(range(205, 1254, 15)):
    cv2.line(panel, (u, 569), (u, 599 if i % 5 == 0 else 581), ivory, 3)
cv2.rectangle(panel, (208, 158), (492, 179), (247, 149, 72), -1)
write("panel.png", panel)
