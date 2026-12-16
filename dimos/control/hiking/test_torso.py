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

"""Check G1 torso observations against independent MuJoCo sensors."""

from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from dimos.control.hiking.torso import torso_imu


def test_pelvis_wxyz_and_joint_rates() -> None:
    dq = np.zeros(29)
    dq[12:15] = [1.0, 2.0, 3.0]
    pelvis_gyro = np.array([4.0, 5.0, 6.0])
    pelvis_gyro.flags.writeable = False
    # A 90 degree pelvis roll points the local +Y axis up.
    gyro, gravity = torso_imu(
        np.sqrt(0.5) * np.array([1.0, 1.0, 0.0, 0.0]), pelvis_gyro, np.zeros(29), dq
    )
    np.testing.assert_allclose(gyro, [6.0, 8.0, 7.0])
    np.testing.assert_allclose(gravity, [0.0, -1.0, 0.0], atol=1e-12)


def test_invalid_measurements() -> None:
    quat = [1.0, 0.0, 0.0, 0.0]
    gyro = np.zeros(3)
    q = np.zeros(29)
    with pytest.raises(ValueError, match="unit norm"):
        torso_imu(np.zeros(4), gyro, q, q)
    with pytest.raises(ValueError, match="gyro"):
        torso_imu(quat, [np.nan, 0, 0], q, q)
    with pytest.raises(ValueError, match="positions"):
        torso_imu(quat, gyro, np.zeros(23), q)
    with pytest.raises(ValueError, match="velocities"):
        torso_imu(quat, gyro, q, np.full(29, np.inf))


def test_moving_waist_matches_mujoco_torso_site() -> None:
    mujoco = pytest.importorskip("mujoco")
    mjcf = Path(__file__).resolve().parents[2] / "robot/unitree/g1/assets/g1_29dof.xml"
    root = ET.parse(mjcf).getroot()
    # FK and gyro sensors need no external mesh downloads. Keep all bodies,
    # joint frames, inertials, actuators and the model's original torso IMU.
    for asset in root.findall("asset"):
        root.remove(asset)
    for body in root.iter("body"):
        for geom in body.findall("geom"):
            body.remove(geom)
    pelvis = root.find("./worldbody/body[@name='pelvis']")
    sensors = root.find("sensor")
    assert pelvis is not None and sensors is not None
    ET.SubElement(pelvis, "site", name="pelvis_imu")
    ET.SubElement(sensors, "gyro", name="pelvis_gyro", site="pelvis_imu")
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    data = mujoco.MjData(model)
    motor_joints = model.actuator_trnid[:, 0]
    rng = np.random.default_rng(42)
    for _ in range(32):
        quat = rng.normal(size=4)
        data.qpos[3:7] = quat / np.linalg.norm(quat)
        data.qvel[:6] = rng.normal(size=6)
        q = rng.uniform(*model.jnt_range[motor_joints].T)
        dq = rng.normal(size=29)
        data.qpos[model.jnt_qposadr[motor_joints]] = q
        data.qvel[model.jnt_dofadr[motor_joints]] = dq
        mujoco.mj_forward(model, data)

        gyro, gravity = torso_imu(data.body("pelvis").xquat, data.sensor("pelvis_gyro").data, q, dq)
        np.testing.assert_allclose(gyro, data.sensor("imu-angular-velocity").data, atol=1e-12)
        np.testing.assert_allclose(gravity, -data.site("imu").xmat.reshape(3, 3)[2], atol=1e-12)
