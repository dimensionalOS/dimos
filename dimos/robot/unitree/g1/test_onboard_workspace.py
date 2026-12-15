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


"""Exercise the onboard RGB-D and registered pelvis join without running a simulation."""

from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.control._control_test_helpers import LocalTransport
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.CameraInfo import CameraInfo
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.perception.fiducial.registration import Registration
from dimos.robot.unitree.g1 import onboard_workspace
from dimos.robot.unitree.g1.lio import WAIST_JOINTS
from dimos.robot.unitree.g1.onboard_workspace import OnboardWorkspace
from dimos.simulation.scenes.kitchen_living.table import REHEARSAL

EXPOSURE = 10.0
WAIST = [0.20, -0.02, 0.06]
BIAS = 0.009


def info(focal: float = 240.0) -> CameraInfo:
    return CameraInfo.from_intrinsics(focal, focal, 160, 120, 320, 240, frame_id="head")


@pytest.fixture
def rig(monkeypatch):
    clock = SimpleNamespace(now=EXPOSURE + 0.02)
    monkeypatch.setattr(onboard_workspace, "time", SimpleNamespace(time=lambda: clock.now))
    module = OnboardWorkspace(
        table_fixture=REHEARSAL,
        world_frame="map",
        pelvis_frame="pelvis",
        optical_frame="head",
        pad_n_per_nm=(10, 10),
        effort_zero_nm=(0.0, 0.0),
        camera=Registration(
            frame_id="torso_link",
            optical_frame="head",
            origin_m=(0.08, 0, 0.40),
            rotation_xyzw=(1, 0, 0, 0),
            depth_bias_m=BIAS,
        ),
    )
    module.workspace_estimate.transport = LocalTransport()
    output = []
    dispose = module.workspace_estimate.subscribe(output.append)
    try:
        yield module, clock, output
    finally:
        dispose()
        module.stop()


async def capture(module: OnboardWorkspace, *, lag: float = 0.0):
    """Render a rim below a level camera, independent of the surveyed pick location."""
    await module.handle_camera_info(info())
    layout = module._load.layout
    x, y, z = layout.top_center
    length, width, height = layout.tote_m
    distance = 0.69 - height
    v, u = np.indices((240, 320))
    a = abs((u - 160) * distance / 240 - 0.04) - length / 2
    b = abs((v - 120) * distance / 240 + 0.025) - width / 2
    rim = (np.maximum(a, b) <= 0) & (np.maximum(a, b) >= -0.015)
    depth = np.where(rim, distance, 0.69) + BIAS
    image = Image(np.rint(depth * 1000).astype(np.uint16), ImageFormat.DEPTH16, "head", EXPOSURE)
    # Back out the pelvis pose from the chosen optical pose and the actual
    # articulated mount. An ignored or incorrectly ordered waist will miss.
    local = module._fk.frame_poses(WAIST, ("head_optical",))["head_optical"]
    rotation = Rotation.from_quat([1, 0, 0, 0]) * Rotation.from_quat(tuple(local.orientation)).inv()
    origin = np.array([x, y, z + 0.69]) - rotation.apply(tuple(local.position))
    root = Pose(position=origin, orientation=rotation.as_quat())
    for dt in (-0.003, 0.003):
        await module.handle_joint_state(
            JointState(
                name=list(reversed(WAIST_JOINTS)),
                position=WAIST[::-1],
                velocity=[0.0] * 3,
                ts=EXPOSURE + dt,
            )
        )
    for name in ("left", "right"):
        motor = JointState(
            ts=EXPOSURE - lag,
            name=[f"{name}_dex1/motor"],
            position=[5.4],
            velocity=[0.0],
            effort=[0.0],
        )
        await getattr(module, f"handle_{name}_motor_state")(motor)
    return image, root, (x + 0.04, y + 0.025, z)


def registered(stamp: float, pose: Pose) -> Odometry:
    return Odometry(ts=stamp, frame_id="map", child_frame_id="pelvis", pose=pose)


@pytest.mark.asyncio
async def test_camera_waits_for_a_bracketing_fix_after_a_gyro_gap(rig):
    module, _, output = rig
    image, root, target = await capture(module)
    await module.handle_odom(registered(EXPOSURE - 0.035, root))
    for ts in (EXPOSURE - 0.04, EXPOSURE):
        await module.handle_imu(Imu(ts=ts))
    await module.handle_depth_image(image)
    assert not output
    await module.handle_odom(registered(EXPOSURE + 0.015, root))
    assert len(output) == 1, module.status()
    assert output[0].ts == EXPOSURE and output[0].frame_id == "map"
    np.testing.assert_allclose(output[0].position_m, target, atol=0.003)


@pytest.mark.asyncio
async def test_gyro_can_bridge_delivery_but_does_not_refresh_localization(rig):
    module, _, output = rig
    image, root, target = await capture(module)
    ts = EXPOSURE - 0.04
    yaw = Rotation.from_euler("z", -0.04)
    earlier = Rotation.from_quat(tuple(root.orientation)) * yaw
    await module.handle_odom(registered(ts, Pose(root.position, earlier.as_quat())))
    for dt in (-0.04, -0.02, 0.0, 0.02, 0.04):
        await module.handle_imu(Imu(ts=EXPOSURE + dt, angular_velocity=Vector3(0, 0, 1)))
    await module.handle_depth_image(image)
    assert len(output) == 1, module.status()
    np.testing.assert_allclose(output[0].position_m, target, atol=0.003)
    with pytest.raises(ValueError, match="recent LiDAR fix"):
        module._camera_root(EXPOSURE + 0.03)
    assert module._roots.samples[-1].ts == ts


@pytest.mark.asyncio
async def test_no_map_bad_frame_expired_image_and_changed_intrinsics_are_not_measurements(rig):
    module, clock, output = rig
    image, root, _ = await capture(module)
    await module.handle_odom(Odometry(ts=9.95, frame_id="lio", child_frame_id="pelvis", pose=root))
    await module.handle_depth_image(image)
    assert not output and not module._pending
    await module.handle_odom(registered(9.99, root))
    image.ts += 0.001
    await module.handle_depth_image(image)
    assert module._pending
    clock.now += 0.10
    await module.handle_odom(registered(10.02, root))
    assert not output
    assert "expired" in module.status()["reason"]
    await module.handle_camera_info(info(245))
    assert "Intrinsics changed" in module.status()["reason"]
    await module.handle_camera_info(info())
    image.ts = clock.now
    await module.handle_depth_image(image)
    assert not output and not module._pending


@pytest.mark.asyncio
async def test_measured_rim_without_synchronous_jaws_cannot_grant_a_pick(rig):
    module, _, output = rig
    image, root, _ = await capture(module, lag=0.09)
    await module.handle_odom(registered(EXPOSURE, root))
    await module.handle_depth_image(image)
    assert not output
    assert "out of sync" in module.status()["reason"]


@pytest.mark.asyncio
@pytest.mark.parametrize("later", [False, True])
async def test_continuous_calibrated_imu_can_cover_one_lost_scan_at_original_exposure(rig, later):
    module, clock, output = rig
    image, root, target = await capture(module)
    module._lever = np.array([0.01, 0.0, 0.03])
    force = Rotation.from_quat(tuple(root.orientation)).inv().apply([0, 0, 9.81])
    stamp = EXPOSURE - 0.08
    await module.handle_odom(registered(stamp, root))
    for dt in np.arange(-0.09, 0.02, 0.01):
        await module.handle_imu(Imu(ts=EXPOSURE + dt, linear_acceleration=Vector3(*force)))
    if later:
        await module.handle_odom(registered(EXPOSURE + 0.01, root))
    await module.handle_depth_image(image)
    assert len(output) == 1, module.status()
    assert output[0].ts == image.ts == EXPOSURE
    np.testing.assert_allclose(output[0].position_m, target, atol=0.003)
    assert module.status()["inertial_bridges"] == 1
    assert module._roots.samples[0].ts == stamp


@pytest.mark.asyncio
async def test_prediction_never_hides_discontinuity_or_conflicting_acceleration(rig):
    module, _, _ = rig
    image, root, _ = await capture(module)
    module._lever = np.zeros(3)
    await module.handle_odom(registered(EXPOSURE - 0.08, root))
    await module.handle_depth_image(image)
    with pytest.raises(ValueError, match="gyro history"):
        module._camera_root(EXPOSURE)
    for dt in np.arange(-0.09, 0.02, 0.01):
        await module.handle_imu(Imu(ts=EXPOSURE + dt))
    with pytest.raises(ValueError, match="disagrees"):
        module._camera_root(EXPOSURE)
    with pytest.raises(ValueError, match="deadline"):
        module._camera_root(EXPOSURE + 0.03)
