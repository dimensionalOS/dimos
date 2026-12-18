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

"""The M20's two Airys in ``m20``: one lidar stream told apart by frame, each at its network and on its mount of the
M20's USD, whose mount frames are where the vendor puts each device."""

import math
from typing import Any

import numpy as np
import pytest

# The M20 blueprint reads its mounts' frames from its USD.
pytest.importorskip("pxr")

from dimos.core.coordination.blueprints import Blueprint, BlueprintAtom
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.packages.m20.blueprints.m20 import m20
from dimos.packages.m20.modules.airy.frames import AIRY_USD_PATH
from dimos.packages.m20.modules.airy.module import M20Airy, M20AiryConfig
from dimos.packages.m20.modules.rockchip_h264.frames import CAMERA_FRAMES, CAMERA_USD_PATH
from dimos.packages.m20.utils.usd import (
    M20_BODY,
    M20_MOUNTS,
    m20_usd,
    mount_pose,
)
from dimos.robot.assets.model import UsdModel
from dimos.utils.usd_utils.frames import usd_frame_pose

FRONT, REAR = "front_lidar/m20airy", "rear_lidar/m20airy"


def _real(**choices: str) -> Blueprint:
    return m20.solidify(choices={"M20Mode": "real", **choices})


def _atom(name: str, **choices: str) -> BlueprintAtom:
    return {atom.name: atom for atom in _real(**choices).active_blueprints}[name]


def _wire(name: str, **choices: str) -> dict[str, Any]:
    atom = _atom(name, **choices)
    return M20AiryConfig(**{**atom.kwargs, "instance_name": atom.name}).to_config_dict()


def test_each_lidar_has_its_network_and_the_vendor_drivers_range_and_clock() -> None:
    front, rear = _wire(FRONT), _wire(REAR)
    assert (
        front["group"],
        front["lidar_ip"],
        front["msop_port"],
        front["difop_port"],
        front["imu_port"],
    ) == (
        "224.10.10.201",
        "10.21.33.201",
        6691,
        7781,
        6681,
    )
    assert (
        rear["group"],
        rear["lidar_ip"],
        rear["msop_port"],
        rear["difop_port"],
        rear["imu_port"],
    ) == (
        "224.10.10.202",
        "10.21.33.202",
        6692,
        7782,
        6682,
    )
    for wire in (front, rear):
        # the vendor NOS driver's range, which the dock detector's reflector posts and obstacle check were tuned on
        assert (wire["min_distance"], wire["max_distance"], wire["use_lidar_clock"]) == (
            0.2,
            60.0,
            True,
        )


def test_both_namespaced_lidars_land_on_lidar_and_the_global_tf() -> None:
    blueprint = _real()
    atoms = {atom.name: atom for atom in blueprint.active_blueprints}
    for name in (FRONT, REAR):
        assert atoms[name].module is M20Airy
        assert blueprint.remapping_map.get((name, "lidar"), "lidar") == "lidar"
        assert blueprint.remapping_map[(name, "imu")] == "lidar_imu"
        # tf is exposed, never namespaced
        assert blueprint.remapping_map.get((name, "tf"), "tf") == "tf"


def test_the_lidars_send_raw_full_sweeps_on_their_mounts() -> None:
    for name, mount in ((FRONT, M20_MOUNTS.front_lidar), (REAR, M20_MOUNTS.rear_lidar)):
        wire = _wire(name)
        assert not any(key.startswith("body_filter") for key in wire)
        # rounded as the vendor driver's build rounds, for the dock detector
        assert wire["fused_multiply_add"] is True
        assert wire["enable_imu"] is True
        # each attached to the controller's mount, its lidar_link right at the mount as airy.usda puts it
        assert _atom(name).kwargs["attached_to"] == mount.name
    airy = UsdModel.from_file(AIRY_USD_PATH)
    top, lidar = (
        usd_frame_pose(airy.usd, path, airy.asset_root) for path in (airy.top_frame, airy.root_link)
    )
    assert np.allclose(np.linalg.inv(top) @ lidar, np.eye(4), atol=1e-9)


def test_frames_are_the_airy_twins_under_its_mount() -> None:
    for name, mount in ((FRONT, M20_MOUNTS.front_lidar), (REAR, M20_MOUNTS.rear_lidar)):
        frames = M20Airy.frame_ids_of(_atom(name))
        # the IMU samples are rotated into the lidar's axes, so they share its frame
        assert frames["lidar_link"] == frames["imu_link"] == f"{mount.name}/lidar_link"


def _matrix(rpy: tuple[float, float, float]) -> np.ndarray:
    q = Quaternion.from_euler(Vector3(*rpy))
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def _in_base(frame: str) -> np.ndarray:
    usd = m20_usd()
    base, mount = (usd_frame_pose(usd.usd, path, usd.asset_root) for path in (M20_BODY, frame))
    return np.linalg.inv(base) @ mount


def test_mounts() -> None:
    for mount, outward in [(M20_MOUNTS.front_lidar, 1.0), (M20_MOUNTS.rear_lidar, -1.0)]:
        pose = _in_base(mount.frame)
        xyz, rpy = mount_pose(mount)
        # the dock detector's mount, as roll, pitch, yaw, is the USD's
        assert np.allclose(pose[:3, 3], xyz, atol=1e-6)
        rotation = pose[:3, :3]
        assert np.allclose(rotation, _matrix(rpy), atol=1e-6)
        # lidar x is up (the IMU's gravity reads +x), its spin axis z looks out its end of the body
        assert np.allclose(rotation @ [1, 0, 0], [0, 0, 1], atol=1e-6)
        assert np.allclose(rotation @ [0, 0, 1], [outward, 0, 0], atol=1e-6)
        assert math.isclose(np.linalg.det(rotation), 1.0, abs_tol=1e-6)


def test_the_imu_mount_holds_the_yesense_unturned_where_the_vendor_puts_it() -> None:
    pose = _in_base(M20_MOUNTS.imu.frame)
    # samples are rotated into base_link's axes (body_axes), so the frame they are stamped in is unturned
    assert np.allclose(pose[:3, :3], np.eye(3), atol=1e-6)
    assert np.allclose(pose[:3, 3], (0.0632, -0.0268, -0.0435), atol=1e-6)


def test_each_camera_sits_on_its_own_mount_where_the_vendor_puts_it_looking_out_its_end() -> None:
    camera = UsdModel.from_file(CAMERA_USD_PATH)
    # the optical frame (z forward, x right, y down) at the camera's center, turned from its mount's x-forward axes
    camera_from_optical = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
    optical = usd_frame_pose(camera.usd, CAMERA_FRAMES["camera_optical"], camera.asset_root)
    assert np.allclose(optical[:3, 3], 0, atol=1e-6)
    assert np.allclose(optical[:3, :3], camera_from_optical, atol=1e-6)
    for mount, outward in ((M20_MOUNTS.front_camera, 1), (M20_MOUNTS.rear_camera, -1)):
        in_base = _in_base(mount.frame) @ optical
        # the centers from the Deep Robotics docs, the rear one turned to look back
        assert np.allclose(in_base[:3, 3], (outward * 0.37646, 0, 0.03738), atol=1e-6)
        facing = np.diag([outward, outward, 1])
        assert np.allclose(in_base[:3, :3], facing @ camera_from_optical, atol=1e-6)
