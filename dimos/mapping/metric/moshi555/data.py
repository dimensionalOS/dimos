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

"""Thin Moshi 555 frame/pose accessors (no OneFormer / mesh pipeline imports)."""

from __future__ import annotations

import csv
import json
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation, Slerp

from dimos.mapping.metric.moshi555 import paths

# Match the absence scheduler used when building presence.json.
HZ = 3.0
START = 1.0
STOP = 163.67

_FRAMES: list[dict] | None = None


def frame_rows() -> list[dict]:
    with paths.recording_frames_csv().open(newline="", encoding="utf-8") as stream:
        results = list(csv.DictReader(stream))
    start = int(results[0]["color_ns"])
    return [dict(row, t=(int(row["color_ns"]) - start) / 1e9) for row in results if row["index"]]


def frames() -> list[dict]:
    """Lazy load of the recording index (requires DIMOS_DATA recording present)."""
    global _FRAMES
    if _FRAMES is None:
        _FRAMES = frame_rows()
    return _FRAMES


def scheduled_rows() -> list[dict]:
    rows = frames()
    times = np.array([row["t"] for row in rows])
    return [rows[int(np.abs(times - t).argmin())] for t in np.arange(START, STOP + 1e-6, 1 / HZ)]


def __getattr__(name: str):
    if name == "FRAMES":
        return frames()
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


def image(row: dict) -> Image.Image:
    return Image.open(f"{paths.recording_prefix(row)}-rgb.png").convert("RGB")


def mask_path(kind: str, row: dict) -> Path:
    return paths.temporal_dir() / "masks" / f"{kind}-{int(row['segment'])}-{int(row['index']):06d}.npz"


def get_calibration(cfg: dict, name: str) -> tuple[np.ndarray, np.ndarray]:
    topic = f"/realsense/{name}_image/camera_info"
    item = cfg["details"][topic]
    return np.array(item["k"]).reshape(3, 3), np.array(item["d"])


def extrinsic(details: dict, target: str) -> np.ndarray:
    queue = [("base_link", np.eye(4))]
    seen: set[str] = set()
    while queue:
        src, matrix = queue.pop(0)
        if src in seen:
            continue
        seen.add(src)
        if src == target:
            return matrix
        for pair, row in details.items():
            a, b = pair.split(" -> ")
            transform = np.eye(4)
            transform[:3, :3] = Rotation.from_quat(row[3:]).as_matrix()
            transform[:3, 3] = row[:3]
            if a == src:
                queue.append((b, matrix @ transform))
            if b == src:
                queue.append((a, matrix @ np.linalg.inv(transform)))
    raise KeyError(target)


class Lift:
    """Color-camera pose from Point-LIO odometry + static extrinsics."""

    def __init__(self) -> None:
        cfg = json.loads(paths.inspection_json().read_text(encoding="utf-8"))
        self.kc, self.dc = get_calibration(cfg, "color")
        self.kd, self.dd = get_calibration(cfg, "depth")
        self.tc, self.td, self.tl = [
            extrinsic(cfg["tf_first"]["/tf_static"], name)
            for name in ("camera_color_optical_frame", "camera_depth_optical_frame", "livox_frame")
        ]
        with np.load(paths.scans_npz()) as data:
            p = data["poses"]
            self.origin = int(data["pose_t"][0])
            self.ts = (data["pose_t"] - self.origin) / 1e9
            self.rot = Slerp(self.ts, Rotation.from_quat(p[:, 3:]))
            self.pos = p[:, :3]

    def pose(self, ns: int) -> np.ndarray:
        t = (ns - self.origin) / 1e9
        hi = np.searchsorted(self.ts, t)
        if not 0 < hi < len(self.ts) or self.ts[hi] - self.ts[hi - 1] > 0.25:
            raise ValueError(f"No nearby pose at {ns}")
        out = np.eye(4)
        out[:3, :3] = self.rot(t).as_matrix()
        out[:3, 3] = [np.interp(t, self.ts, self.pos[:, i]) for i in range(3)]
        return out
