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

"""The OpenYAM joint correction, alone and in the connection, without opening CAN."""

import json
from pathlib import Path
import time

import numpy as np
import pytest

from dimos.control.mit.arm import ArmReading
from dimos.control.policy_tracker import ArmSample, PolicyTracker
from dimos.robot.assets.model import RobotModel
from dimos.robot.manipulators.damiao.arm import DamiaoArm
from dimos.robot.manipulators.openyam.config import OPENYAM
from dimos.robot.manipulators.openyam.connection import OpenYamConnection, OpenYamPolicyArm
from dimos.robot.manipulators.openyam.joint_correction import JointCorrection
from dimos.robot.manipulators.openyam.joints import OPENYAM_ARM_JOINTS

OFFSET = (0.0, 0.07, 0.002, -0.03, -0.01, 0.0)
HOME = (0.0, 1.047, 1.047, 0.0, 0.0, 0.0)


def _write(path: Path, offset=OFFSET, compliance=(0.0,) * 6, joints=OPENYAM_ARM_JOINTS) -> Path:
    path.write_text(
        json.dumps(
            {
                "joints": list(joints),
                "offset_rad": list(offset),
                "compliance_rad_per_nm": list(compliance),
            }
        )
    )
    return path


@pytest.fixture
def massless_model(tmp_path) -> RobotModel:
    names = (*OPENYAM_ARM_JOINTS, "joint7")
    urdf = tmp_path / "arm.urdf"
    urdf.write_text(
        '<robot name="test"><link name="base"/>'
        + "".join(
            f'<link name="link{i}"/>'
            f'<joint name="{name}" type="revolute"><parent link="{parent}"/>'
            f'<child link="link{i}"/><axis xyz="0 0 1"/>'
            '<limit lower="-3" upper="3" effort="1" velocity="1"/></joint>'
            for i, (name, parent) in enumerate(
                zip(names, ("base", *(f"link{j}" for j in range(6))), strict=True)
            )
        )
        + "</robot>"
    )
    return RobotModel.from_file(urdf).with_fixed_frame("arm_tcp", "link5")


def test_offset_and_compliance_round_trip() -> None:
    correction = JointCorrection(
        tuple(OPENYAM_ARM_JOINTS),
        np.array(OFFSET),
        np.array([0.0, 0.002, 0.004, 0.0, 0.0, 0.0]),
        OPENYAM.model,
    )
    for encoder in (HOME, (0.3, 2.0, 1.2, 0.4, -0.5, 1.0)):
        true = correction.true_from_encoder(encoder)
        gravity = correction.gravity(encoder)
        assert np.allclose(
            true, np.add(encoder, OFFSET) + correction.compliance_rad_per_nm * gravity
        )
        assert np.allclose(correction.encoder_from_true(true), encoder, atol=1e-7)


def test_load_checks_the_file(tmp_path, massless_model) -> None:
    path = _write(tmp_path / "ok.json")
    loaded = JointCorrection.load(path, massless_model, OPENYAM_ARM_JOINTS)
    assert np.allclose(loaded.offset_rad, OFFSET)
    assert "yam_joint2 +4.01 deg" in loaded.describe()
    with pytest.raises(ValueError, match="corrects"):
        JointCorrection.load(
            _write(tmp_path / "other.json", joints=[f"j{i}" for i in range(6)]),
            massless_model,
            OPENYAM_ARM_JOINTS,
        )
    with pytest.raises(ValueError, match="refit"):
        JointCorrection.load(
            _write(tmp_path / "big.json", offset=(0.0, 0.5, 0, 0, 0, 0)),
            massless_model,
            OPENYAM_ARM_JOINTS,
        )


@pytest.fixture
def modules():
    made: list[OpenYamConnection] = []
    try:
        yield made
    finally:
        for module in made:
            module.stop()


def _connection(tmp_path, model, mocker, modules, *, policy: bool) -> OpenYamConnection:
    module = OpenYamConnection(
        can_port="fake",
        model=model,
        use_rl_policy=policy,
        joint_correction=str(_write(tmp_path / "joint_correction.json")),
        deadman_timeout_s=0.2,
    )
    modules.append(module)
    module._load_correction()
    module._arm = mocker.Mock(spec=OpenYamPolicyArm if policy else DamiaoArm)
    module._connected = True
    return module


def test_state_is_published_in_true_angles_and_the_tracker_keeps_encoder_ones(
    tmp_path, massless_model, mocker, modules
) -> None:
    module = _connection(tmp_path, massless_model, mocker, modules, policy=True)
    module._tracker = mocker.Mock(spec=PolicyTracker)
    mocker.patch.object(module, "_select_policy_locked")
    encoder = [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.02]
    module._arm.read.return_value = ArmReading(encoder, [0.0] * 7, [0.0] * 7)
    reading = module._read_state()
    assert np.allclose(reading.position[:6], np.add(encoder[:6], OFFSET))
    assert reading.position[6] == 0.02  # the jaw is not corrected
    assert module._sample is not None
    assert module._sample.q == tuple(encoder[:6])
    assert module.joint_correction()["offset_rad"] == list(OFFSET)


def test_policy_joint_targets_become_encoder_targets(
    tmp_path, massless_model, mocker, modules
) -> None:
    module = _connection(tmp_path, massless_model, mocker, modules, policy=True)
    module._bounds = ((-2.0, 2.0),) * 6
    module._sample = ArmSample(time.monotonic(), (0.0,) * 6, (0.0,) * 6)
    module._tracker = mocker.Mock(spec=PolicyTracker)
    mocker.patch.object(module, "_note_command_locked")
    module.write({f"yam/{name}/position": 0.5 for name in OPENYAM_ARM_JOINTS})
    assert module._joint_goal is not None
    assert np.allclose(module._joint_goal.target, np.subtract(0.5, OFFSET))


def test_stock_joint_targets_become_encoder_targets(
    tmp_path, massless_model, mocker, modules
) -> None:
    module = _connection(tmp_path, massless_model, mocker, modules, policy=False)
    module._encoder = (0.0, 0.3, 0.3, 0.0, 0.0, 0.0)
    # A partial target: the joints it leaves out keep their present (true) angles.
    module.write({"yam/yam_joint2/position": 0.9, "yam/joint7/position": 0.03})
    sent = module._arm.command.call_args.args[0]
    assert sent["yam_joint2"] == pytest.approx(0.9 - OFFSET[1])
    assert sent["joint7"] == 0.03
    assert set(sent) == {"yam_joint2", "joint7"}


def test_correction_is_off_by_default(tmp_path, massless_model, mocker, modules) -> None:
    module = OpenYamConnection(can_port="fake", model=massless_model, use_rl_policy=False)
    modules.append(module)
    module._load_correction()
    module._arm = mocker.Mock(spec=DamiaoArm)
    module._arm.read.return_value = ArmReading([0.1] * 7, [0.0] * 7, [0.0] * 7)
    assert module._read_state().position == [0.1] * 7
    assert module.joint_correction() is None
