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

"""The config the native camera's binary is sent."""

from pathlib import Path

import pytest

from dimos.hardware.hardware_module import Mount
from dimos.robot.assets.model import UsdModel
from dimos.sim2.sensors.camera.config import CameraConfig
from dimos.sim2.sensors.camera.modules.camera import SimCameraDevice
from dimos.sim2.sensors.camera.modules.native_camera import (
    NativeCamera,
    NativeCameraConfig,
    native_camera,
    staged_camera_config,
)
from dimos.sim2.sensors.camera.test_staging import _STAGE, POST


def test_the_stamped_frame_reaches_the_binary():
    camera = CameraConfig("camera_optical")
    config = NativeCameraConfig(frame_id=camera.frame_id, width=camera.width, height=camera.height)
    sent = config.to_config_dict()
    # frame_id is a module base field, dropped from the stdin JSON unless opted in.
    assert sent["frame_id"] == "camera_optical"
    assert "usd_frame_id" not in sent and "bake" not in sent


def test_a_camera_is_staged_with_the_body_it_rides_and_hides():
    pytest.importorskip("pxr")
    staged = staged_camera_config(UsdModel.from_layer(_STAGE), POST, cache_max_gb=2.0)
    assert staged["bodies"] == ["world/box", "world/post"]
    # The camera rides the post, which it does not draw.
    assert (staged["mount_body"], staged["hidden"]) == (1, [1])
    assert len(staged["mount_offset"]) == 16 and staged["cache_max_gb"] == 2.0
    assert Path(staged["usd"]).exists()
    shown = staged_camera_config(UsdModel.from_layer(_STAGE), POST, hide_camera_bodies=False)
    assert shown["hidden"] == []


def test_a_native_camera_draws_its_device_s_usd_camera_under_the_mount():
    pytest.importorskip("pxr")
    blueprint = native_camera(
        Mount(frame="room/spawn", name="spawn"),
        CameraConfig("camera_optical"),
        h264_bitrate_bps=900_000,
    )
    atoms = {atom.module: atom for atom in blueprint.blueprints}
    assert set(atoms) == {SimCameraDevice, NativeCamera}
    renderer = atoms[NativeCamera]
    assert renderer.instance_name == "spawn/camera_renderer"
    # Stamped in the device's optical frame and drawn from its USD Camera prim, as tf names its roles under the mount.
    assert renderer.kwargs["frame_id"] == "spawn/camera_optical"
    assert renderer.kwargs["usd_frame_id"] == "spawn/usd_camera"
    assert renderer.kwargs["h264_bitrate_bps"] == 900_000
    assert blueprint.remapping_map[("spawn/camera_renderer", "color_image")] == "spawn/color_image"
