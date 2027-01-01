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

"""The M20 body's USD and the tf it publishes."""

import math

import pytest

pytest.importorskip("pxr")

from dimos.hardware.hardware_module import hardware_frame_ids
from dimos.robot.deeprobotics.m20 import constants
from dimos.robot.deeprobotics.m20.sim2.modules.robot import (
    CAMERA_OPTICAL,
    M20_MOUNTS,
    M20Body,
    M20BodyConfig,
    m20_sim_usd,
)
from dimos.robot.deeprobotics.m20.sim2.sensors.modules.cameras import CALIBRATION_DIR, m20_camera
from dimos.sim2.sensors.camera.config import USD_CAMERA
from dimos.sim2.sensors.camera.modules.camera import CameraModuleConfig
from dimos.simulation.m20_sim.world import STAND_HEIGHT as M20_STAND_HEIGHT
from dimos.utils.usd_utils.frames import usd_frame_pose
from dimos.utils.usd_utils.pxr import load_pxr, open_stage

# Read off the field, not a built config: building one makes its USD, at collection.
SETTLE_M = M20BodyConfig.model_fields["settle_m"].default
STAND_HEIGHT = M20_STAND_HEIGHT + SETTLE_M

# The material the textured look adds (visuals.usda in the archive).
M20_LOOK = "M20Look"


def test_the_body_stands_with_a_mount_per_device():
    usd = M20BodyConfig().usd
    assert usd_frame_pose(usd.usd, "M20/base_link", usd.asset_root)[2, 3] == pytest.approx(
        STAND_HEIGHT
    )
    for frame in M20_MOUNTS.roles().values():
        usd_frame_pose(usd.usd, frame, usd.asset_root)
    imu = usd_frame_pose(usd.usd, M20_MOUNTS.imu.frame, usd.asset_root)
    assert imu[:3, 3] == pytest.approx(
        [x + y for x, y in zip(constants.IMU_XYZ_M, (0, 0, STAND_HEIGHT), strict=True)]
    )


def test_its_physics_needs_no_textured_look():
    usd = M20BodyConfig().usd
    assert M20_LOOK not in usd.usd
    assert usd == m20_sim_usd(None, SETTLE_M)


@pytest.mark.self_hosted  # Downloads the M20's 9 MB textured look.
def test_its_textured_look_is_drawn_when_the_cameras_ask_for_it():
    usd = M20BodyConfig(textured=True).usd
    assert M20_LOOK in usd.usd
    assert usd == m20_sim_usd(M20BodyConfig.model_fields["visuals"].default, SETTLE_M)


def test_its_legs_start_in_the_standing_pose():
    pxr, usd = load_pxr(), M20BodyConfig().usd
    stage = open_stage(usd.usd, root=usd.asset_root)
    joints = {prim.GetName(): prim for prim in stage.Traverse() if prim.IsA(pxr.UsdPhysics.Joint)}
    targets = {
        name: pxr.UsdPhysics.DriveAPI(joints[name], "angular").GetTargetPositionAttr().Get()
        for name in constants.STAND_JOINT_POSITIONS
    }
    assert targets == pytest.approx(
        {name: math.degrees(radians) for name, radians in constants.STAND_JOINT_POSITIONS.items()}
    )


def test_where_the_body_is_is_left_to_slam():
    config = M20BodyConfig()
    ids = hardware_frame_ids(config.usd, config.tf_frames_local, "robot_open", M20Body.mounts)
    edges = M20Body.hardware_edge_ids(
        config.model_copy(update={"attached_to": "robot_open"}), ids, "robot_open"
    )
    assert (ids["M20"], ids["base_link"]) not in edges
    assert ("robot_open", ids["M20"]) in edges
    assert ids["base_link"] == "robot_open/base_link"


def test_with_no_slam_the_body_s_true_pose_goes_on_tf():
    config = M20BodyConfig(body_pose_on_tf=True)
    ids = hardware_frame_ids(config.usd, config.tf_frames_local, "robot_open", M20Body.mounts)
    edges = M20Body.hardware_edge_ids(
        config.model_copy(update={"attached_to": "robot_open"}), ids, "robot_open"
    )
    assert (ids["M20"], ids["base_link"]) in edges


def test_only_its_collision_shapes_touch_the_world():
    mujoco = pytest.importorskip("mujoco")
    # MuJoCo USD loads through load_pxr, so on Linux Drake loads before it.
    load_pxr()
    pytest.importorskip("mujoco._usd", exc_type=ModuleNotFoundError)
    from dimos.sim2.scene import usd_layer

    model = mujoco.MjSpec.from_file(str(usd_layer(M20BodyConfig().usd))).compile()
    touching = {
        mujoco.mjtGeom(model.geom_type[g]).name
        for g in range(model.ngeom)
        if model.geom_contype[g] or model.geom_conaffinity[g]
    }
    # its visual meshes' hulls once touched the ground beside the wheels' cylinders and turned it standing still
    assert "mjGEOM_MESH" not in touching


def test_each_camera_twin_looks_out_of_its_mount_down_its_usd_cameras_minus_z():
    usd = M20BodyConfig().usd
    for camera in (M20_MOUNTS.front_camera, M20_MOUNTS.rear_camera):
        mount = usd_frame_pose(usd.usd, camera.frame, usd.asset_root)
        twin = CameraModuleConfig(
            sensor=m20_camera(
                CALIBRATION_DIR / f"{camera.name}.yaml", 64, 36, 10, CAMERA_OPTICAL[camera.name]
            )
        )
        lens, optical = (
            mount @ usd_frame_pose(twin.usd.usd, twin.tf_frames_local[role], twin.usd.asset_root)
            for role in (USD_CAMERA, CAMERA_OPTICAL[camera.name])
        )
        # The camera frame is x forward, z up: the USD Camera looks down its -z with +y up, the optical frame down its z with +y down.
        assert -lens[:3, 2] == pytest.approx(mount[:3, 0], abs=1e-6)
        assert lens[:3, 1] == pytest.approx(mount[:3, 2], abs=1e-6)
        assert optical[:3, 2] == pytest.approx(mount[:3, 0], abs=1e-6)
        assert optical[:3, 1] == pytest.approx(-mount[:3, 2], abs=1e-6)
        assert optical[:3, 3] == pytest.approx(mount[:3, 3])
