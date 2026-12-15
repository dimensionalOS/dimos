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

"""Pose, lever-arm velocity and capture-time contracts for G1 localization."""

from collections.abc import Iterator

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.control._control_test_helpers import LocalTransport
from dimos.msgs.geometry_msgs.Pose import Pose
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.tf2_msgs.TFMessage import TFMessage
from dimos.robot.unitree.g1.lio import (
    WAIST_JOINTS,
    G1Lio,
    InitialWorldAlignment,
    WaistHistory,
    pelvis_odometry,
)


def test_waist_motion_does_not_invent_pelvis_translation() -> None:
    # Sensor on a 0.4m lever, currently facing world +y, rotating at 2 rad/s.
    pose = Pose(position=[0, 0.4, 0], orientation=Rotation.from_euler("z", np.pi / 2).as_quat())
    sensor = Odometry(
        ts=5,
        frame_id="lio",
        child_frame_id="imu",
        pose=pose,
        twist=Twist(linear=[0, 0.8, 0], angular=[0, 0, 2]),
    )
    result = pelvis_odometry(sensor, pose, Twist(linear=[-0.8, 0, 0], angular=[0, 0, 2]), "pelvis")
    np.testing.assert_allclose(tuple(result.position), [0, 0, 0], atol=1e-12)
    np.testing.assert_allclose(tuple(result.linear_velocity), [0, 0, 0], atol=1e-12)
    np.testing.assert_allclose(tuple(result.angular_velocity), [0, 0, 0], atol=1e-12)
    np.testing.assert_allclose(tuple(result.orientation), [0, 0, 0, 1], atol=1e-12)
    assert (result.ts, result.frame_id, result.child_frame_id) == (5, "lio", "pelvis")


def test_base_rotation_removes_sensor_lever_arm_velocity() -> None:
    # Pelvis yaw is 90deg, body velocity +x=1, angular velocity +z=2.
    # Sensor is 0.4m along pelvis x, rotated upside down like the MID-360.
    world_pelvis = Rotation.from_euler("z", np.pi / 2)
    pelvis_sensor = Rotation.from_euler("x", np.pi)
    sensor = Odometry(
        ts=6,
        frame_id="lio",
        child_frame_id="imu",
        pose=Pose(position=[2, 3.4, 0.8], orientation=(world_pelvis * pelvis_sensor).as_quat()),
        twist=Twist(linear=[1, -0.8, 0], angular=[0, 0, -2]),
    )
    result = pelvis_odometry(
        sensor, Pose(position=[0.4, 0, 0], orientation=pelvis_sensor.as_quat()), Twist(), "pelvis"
    )
    np.testing.assert_allclose(tuple(result.position), [2, 3, 0.8], atol=1e-12)
    np.testing.assert_allclose(tuple(result.linear_velocity), [1, 0, 0], atol=1e-12)
    np.testing.assert_allclose(tuple(result.angular_velocity), [0, 0, 2], atol=1e-12)
    np.testing.assert_allclose(tuple(result.orientation), world_pelvis.as_quat(), atol=1e-12)


def joints(ts: float, value: float = 0, speed: float = 0) -> JointState:
    return JointState(ts=ts, name=list(WAIST_JOINTS), position=[value] * 3, velocity=[speed] * 3)


def test_waist_interpolation_uses_capture_time_and_rejects_extrapolation() -> None:
    history = WaistHistory(0.02)
    history.add(joints(1, 0, 1))
    history.add(joints(1.01, 0.02, 3))
    sample = history.at(1.005)
    np.testing.assert_allclose(sample.q, [0.01] * 3)
    np.testing.assert_allclose(sample.dq, [2] * 3)
    for stamp in (0.99, 1.02):
        with pytest.raises(ValueError, match="bracketing"):
            history.at(stamp)
    history.add(joints(1.10))
    with pytest.raises(ValueError, match="gap"):
        history.at(1.05)


@pytest.mark.parametrize(
    "bad",
    [
        joints(1),
        joints(float("nan")),
        joints(2, float("nan")),
        JointState(ts=2, name=list(WAIST_JOINTS), position=[0] * 3),
        JointState(ts=2, name=[WAIST_JOINTS[0]] * 3, position=[0] * 3, velocity=[0] * 3),
    ],
)
def test_bad_encoder_data_cannot_replace_valid_history(bad: JointState) -> None:
    history = WaistHistory(0.02)
    history.add(joints(1))
    with pytest.raises(ValueError):
        history.add(bad)
    assert len(history.samples) == 1
    assert history.at(1).ts == 1


@pytest.fixture
def module(request: pytest.FixtureRequest) -> Iterator[G1Lio]:
    m = G1Lio(
        sensor_frame="imu",
        pelvis_frame="pelvis",
        odometry_frame="lio",
        torso_from_imu_xyz=(0, 0, 0.4),
        torso_from_imu_rpy=(np.pi, 0, 0),
        **getattr(request, "param", {}),
    )
    m.pelvis_odometry.transport = LocalTransport()
    try:
        yield m
    finally:
        m.stop()


@pytest.mark.asyncio
async def test_module_waits_for_matching_encoders_and_ignores_duplicate_odometry(
    module: G1Lio,
) -> None:
    output: list[Odometry] = []
    unsubscribe = module.pelvis_odometry.subscribe(output.append)
    try:
        module._capture_joint_state(joints(1))
        odom = Odometry(ts=1.005, frame_id="lio", child_frame_id="imu")
        await module.handle_lidar_odometry(odom)
        assert output == []
        assert "bracketing" in module.status()["reason"]
        module._capture_joint_state(joints(1.01))
        assert len(output) == 1
        assert output[0].ts == 1.005
        assert output[0].child_frame_id == "pelvis"
        assert module.status()["world_aligned"] is False
        await module.handle_lidar_odometry(odom)
        assert len(output) == 1
        assert "did not increase" in module.status()["reason"]
    finally:
        unsubscribe()


@pytest.mark.asyncio
async def test_wrong_localization_frame_is_rejected(module: G1Lio) -> None:
    await module.handle_lidar_odometry(Odometry(ts=1, frame_id="truth", child_frame_id="imu"))
    assert module.status()["published"] == 0
    assert module.status()["reason"] == "Point-LIO odometry frame mismatch"


def test_one_time_alignment_preserves_estimated_motion_and_child_local_velocity() -> None:
    alignment = InitialWorldAlignment(0.03)
    # Capture lies halfway between world references. Initial LIO pelvis is
    # below its IMU-origin plane; the world pelvis is at normal standing height.
    for ts, x, yaw in ((1.0, 2.0, 80), (1.02, 2.02, 100)):
        alignment.add(
            Odometry(
                ts=ts,
                pose=Pose(
                    position=[x, 3, 0.8],
                    orientation=Rotation.from_euler("z", yaw, degrees=True).as_quat(),
                ),
            )
        )
    estimate = Odometry(
        ts=1.01,
        child_frame_id="pelvis",
        pose=Pose(position=[0, 0, -0.4]),
        twist=Twist(linear=[1, 0, 0], angular=[0, 0, 0.2]),
    )
    first = alignment.apply(estimate, "world")
    np.testing.assert_allclose(tuple(first.position), [2.01, 3, 0.8], atol=1e-12)
    np.testing.assert_allclose(tuple(first.orientation), [0, 0, np.sqrt(0.5), np.sqrt(0.5)])
    assert (first.ts, first.frame_id, first.child_frame_id) == (1.01, "world", "pelvis")
    # Subsequent truth changes, including a huge jump, cannot correct drift.
    alignment.add(Odometry(ts=2, pose=Pose(position=[500, 300, 10])))
    estimate = Odometry(
        ts=2,
        child_frame_id="pelvis",
        pose=Pose(position=[0.1, 0, -0.4]),
        twist=Twist(linear=[1, 0, 0], angular=[0, 0, 0.2]),
    )
    moved = alignment.apply(estimate, "world")
    np.testing.assert_allclose(tuple(moved.position), [2.01, 3.1, 0.8], atol=1e-12)
    np.testing.assert_allclose(tuple(moved.linear_velocity), [1, 0, 0], atol=1e-12)
    np.testing.assert_allclose(tuple(moved.angular_velocity), [0, 0, 0.2], atol=1e-12)
    assert alignment.capture_time == 1.01


def test_world_alignment_never_extrapolates_or_spans_missing_reference_data() -> None:
    alignment = InitialWorldAlignment(0.03)
    alignment.add(Odometry(ts=1))
    with pytest.raises(ValueError, match="bracketing"):
        alignment.apply(Odometry(ts=1.01), "world")
    alignment.add(Odometry(ts=1.1))
    with pytest.raises(ValueError, match="capture gap"):
        alignment.apply(Odometry(ts=1.01), "world")
    assert alignment.transform is None
    with pytest.raises(ValueError, match="timestamps"):
        alignment.add(Odometry(ts=1.1))
    with pytest.raises(ValueError, match="finite"):
        alignment.add(Odometry(ts=1.2, pose=Pose(position=[np.nan, 0, 0])))
    assert len(alignment.samples) == 2


@pytest.mark.parametrize(
    "module", [{"alignment_source": "premap", "world_frame": "map"}], indirect=True
)
@pytest.mark.asyncio
async def test_rejects_inverted_manual_premap_fix(module: G1Lio) -> None:
    await module.handle_tf(
        TFMessage(
            Transform(
                ts=1.0,
                frame_id="lio",
                child_frame_id="map",
                rotation=Quaternion(*Rotation.from_euler("x", np.pi).as_quat()),
            )
        )
    )
    assert not module.status()["world_aligned"]
    assert "gravity" in module.status()["reason"]


@pytest.mark.parametrize(
    "module", [{"alignment_source": "premap", "world_frame": "map"}], indirect=True
)
@pytest.mark.asyncio
async def test_only_a_fixed_lidar_match_can_locate_new_scans_in_the_saved_map(
    module: G1Lio,
) -> None:
    observed: list[Odometry] = []
    subscription = module.pelvis_odometry.subscribe(observed.append)

    def scan(ts: float, x: float = 2) -> Odometry:
        return Odometry(ts=ts, frame_id="lio", child_frame_id="imu", pose=Pose(position=[x, 1, 0]))

    fix = Transform(
        ts=1.01,
        frame_id="lio",
        child_frame_id="map",
        translation=Vector3(2, 0, 0),
        rotation=Quaternion(*Rotation.from_euler("z", np.pi / 2).as_quat()),
    )
    try:
        module._capture_joint_state(joints(1))
        module._capture_joint_state(joints(1.02))
        await module.handle_initial_world_odometry(
            Odometry(ts=1.001, frame_id="map", child_frame_id="pelvis")
        )
        await module.handle_tf(
            TFMessage(fix.inverse(), Transform(frame_id="lio", child_frame_id="truth"))
        )
        await module.handle_lidar_odometry(scan(1.001))
        assert not observed and not module.status()["world_aligned"]
        await module.handle_tf(TFMessage(fix))
        assert not observed
        await module.handle_lidar_odometry(scan(1.012))
        assert len(observed) == 1
        assert observed[0].ts == 1.012 and observed[0].frame_id == "map"
        assert observed[0].x == pytest.approx(1)
        await module.handle_tf(TFMessage(fix))
        await module.handle_lidar_odometry(scan(1.013, x=2.1))
        assert len(observed) == 2
        # A local +X displacement becomes saved -Y, independent of the waist offset.
        assert observed[1].y - observed[0].y == pytest.approx(-0.1)
        await module.handle_tf(TFMessage(Transform(frame_id="lio", child_frame_id="map")))
        await module.handle_tf(TFMessage(fix))
        await module.handle_lidar_odometry(scan(1.014))
        assert len(observed) == 2 and not module.status()["world_aligned"]
        assert "changed" in module.status()["reason"]
    finally:
        subscription()


@pytest.mark.parametrize(
    "module", [{"alignment_source": "simulator_truth_once", "world_frame": "world"}], indirect=True
)
@pytest.mark.asyncio
async def test_module_requires_capture_matched_alignment_before_publishing_world_pose(
    module: G1Lio,
) -> None:
    output: list[Odometry] = []
    unsubscribe = module.pelvis_odometry.subscribe(output.append)
    try:
        module._capture_joint_state(joints(1))
        module._capture_joint_state(joints(1.02))
        await module.handle_initial_world_odometry(
            Odometry(ts=1, frame_id="wrong", child_frame_id="pelvis")
        )
        assert module.status()["reason"] == "World alignment reference frame mismatch"
        await module.handle_initial_world_odometry(
            Odometry(
                ts=1, frame_id="world", child_frame_id="pelvis", pose=Pose(position=[2, 0, 0.8])
            )
        )
        await module.handle_lidar_odometry(Odometry(ts=1.01, frame_id="lio", child_frame_id="imu"))
        assert output == []
        assert "world poses bracketing" in module.status()["reason"]
        await module.handle_initial_world_odometry(
            Odometry(
                ts=1.02,
                frame_id="world",
                child_frame_id="pelvis",
                pose=Pose(position=[2.02, 0, 0.8]),
            )
        )
        np.testing.assert_allclose(tuple(output[0].position), [2.01, 0, 0.8], atol=1e-12)
        assert output[0].frame_id == "world"
        status = module.status()
        assert status["world_aligned"] is True
        assert status["alignment_source"] == "simulator_truth_once"
        assert status["alignment_capture_time"] == 1.01
        # A truth packet cannot independently publish or adjust the result.
        await module.handle_initial_world_odometry(
            Odometry(
                ts=1.03, frame_id="world", child_frame_id="pelvis", pose=Pose(position=[500, 0, 0])
            )
        )
        assert len(output) == 1
        assert module.status()["alignment_pose"] == status["alignment_pose"]
    finally:
        unsubscribe()
