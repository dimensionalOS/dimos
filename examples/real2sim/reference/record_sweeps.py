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

"""Encode the fixture XYZ as moving sensor measurements in a closed DimOS recording.

This isolates timing, frames, storage and deskew. The visibility samples
come from Blender's original scan path. The changing sensor coordinates are
a reversible transform of those samples, without a second visibility pass.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.memory.store.sqlite import SqliteStore
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.PointCloud2 import PointCloud2


def record(inputs: Path, folder: Path) -> None:
    folder.mkdir()
    xyz = np.load(inputs / "lidar.npy", allow_pickle=False)
    clock = 0.037
    mount = Rotation.from_euler("zyx", [11, -9, 3], degrees=True)
    lever = np.array([0.041, 0.008, 0.125])
    n = 96
    phase = np.linspace(0.0, 2 * np.pi, n + 1)
    centers = np.column_stack(
        (1.3 * np.cos(phase), 1.15 * np.sin(phase), 1.05 + 0.25 * np.sin(2 * phase))
    )
    yaw = phase + np.pi
    with SqliteStore(path=folder / "walk.db") as store:
        poses = store.stream("sensor_odometry", Odometry)
        scans = store.stream("lidar_raw", PointCloud2)
        for i in range(n + 1):
            stamp = 100 + i * 0.125
            q = Rotation.from_euler("z", yaw[i]).as_quat()
            pose = Pose(position=Vector3(*centers[i]), orientation=Quaternion(*q))
            poses.append(
                Odometry(ts=stamp, frame_id="map", child_frame_id="rig", pose=pose),
                ts=stamp + 0.006,
            )
        for i, points in enumerate(np.array_split(xyz, n)):
            stamp = 100 + i * 0.125
            ns = np.linspace(1000, 124_999_000, len(points), dtype=np.uint32)
            t = ns.astype(float) / 125_000_000
            p = centers[i] + t[:, None] * (centers[i + 1] - centers[i])
            angle = yaw[i] + t * (yaw[i + 1] - yaw[i])
            local = Rotation.from_euler("z", angle[:, None]).inv().apply(points - p)
            measured = mount.inv().apply(local - lever).astype(np.float32)
            scan = PointCloud2.from_numpy(
                measured, frame_id="scanner", timestamp=stamp - clock, offset_times=ns
            )
            scans.append(scan, ts=stamp + 0.150)
    settings = {
        "intrinsics": json.loads((inputs / "known.json").read_bytes())["intrinsics"],
        "rig": dict(
            scans="lidar_raw",
            poses="sensor_odometry",
            translation_m=lever.tolist(),
            rotation_xyzw=mount.as_quat().tolist(),
            clock_offset_s=clock,
        ),
    }
    (folder / "rig.json").write_text(json.dumps(settings, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inputs", type=Path)
    parser.add_argument("folder", type=Path)
    args = parser.parse_args()
    record(args.inputs, args.folder)
