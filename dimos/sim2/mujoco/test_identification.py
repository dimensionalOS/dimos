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

"""Recovery from independently stepped actuators through the mounted Sim2 path."""

from hashlib import sha256
from pathlib import Path

import numpy as np

import pytest

pytest.importorskip("pxr")
pytest.importorskip("mujoco._usd")

from dimos.control.calibration.dynamics import DynamicsCalibration, JointValue
from dimos.robot.assets.model import UsdModel
from dimos.sim2.devices import SimulatedRobot
from dimos.sim2.mujoco.identification import JointReplay, Parameter, identify, score
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.projection import JointTargets
from dimos.sim2.scene import TOY
from dimos.utils.usd_utils.layers import usd_under_namespace


def _plant(profile: DynamicsCalibration | None = None, mount: str = "dog") -> MujocoBackend:
    device = UsdModel.from_file(TOY)
    scene = UsdModel.from_layer(usd_under_namespace(device.usd, mount, device.asset_root))
    return MujocoBackend(
        scene, [SimulatedRobot(mount, device)], calibration={mount: profile} if profile else {}
    )


def _motion(plant: MujocoBackend, reference: MujocoBackend, effort: float) -> JointReplay:
    plant.reset()
    reference.reset()
    commands = [JointTargets("dog", ("neck",), effort=(u,)) for u in (effort, -effort, 0.0)]
    q = []
    idx = reference.model.joint("dog/neck").qposadr[0]
    for command in commands:
        for i in range(10):
            reference.advance(1, [command] if i == 0 else [])
            q.append(reference.data.qpos[idx])
    # Off-grid second command takes effect on step 10. Only the predictions
    # are interpolated, with a different measurement clock on the encoder.
    dt = plant.timestep
    obs = np.array([1.0, 4.5, 6.0, 9.2, 10.0, 11.0, 16.0, 21.3, 25.0, 30.0])
    values = np.interp(obs, np.arange(1, 31), q)
    return JointReplay.prepare(
        plant,
        capture_sha256=sha256(values.tobytes()).hexdigest(),
        command_s=np.array([-0.5, 9.25, 20]) * dt,
        commands=commands,
        positions={"dog/neck": (obs * dt, values)},
    )


def test_identification_reloads_on_a_different_mount_and_predicts_a_new_motion(
    tmp_path: Path,
) -> None:
    nominal = _plant()
    prior = float(nominal.model.joint("dog/neck").damping[0])
    truth = DynamicsCalibration(
        schema_version=1,
        unit="fixture",
        model_sha256=nominal.device_revision("dog"),
        fit_sha256=("0" * 64,),
        values=(JointValue(joint="neck", property="damping", value=0.045),),
    )
    reference = _plant(truth)
    train = _motion(nominal, reference, 0.02)
    test = _motion(nominal, reference, -0.035)
    np.testing.assert_allclose(
        train.predict(reference)["dog/neck"], train.positions["dog/neck"][1], atol=1e-10
    )
    assert score(reference, [train])["dog/neck"] < 1e-10
    fit = identify(
        nominal,
        [train],
        [Parameter(("neck",), "damping", 0.02, 0.0, 0.1)],
        unit="test",
        mount="dog",
    )
    assert fit.calibration.values[0].value == pytest.approx(0.045, rel=1e-4)
    assert fit.sensitivity[0] > 0
    assert nominal.model.joint("dog/neck").damping[0] == prior
    path = tmp_path / "response.json"
    fit.calibration.save(path)
    profile = DynamicsCalibration.load(path)
    assert profile.revision == fit.calibration.revision
    after = _plant(profile)
    after.reset()
    assert score(after, [test])["dog/neck"] < score(nominal, [test])["dog/neck"] * 1e-4
    with pytest.raises(ValueError, match="fit capture"):
        score(after, [train])
    other = _plant(profile, mount="other")
    assert other.model.joint("other/neck").damping[0] == profile.values[0].value
    with pytest.raises(ValueError, match="same scene"):
        score(other, [test])
    with pytest.raises(ValueError, match="different model"):
        _plant(profile.model_copy(update={"model_sha256": "a" * 64}))


def test_fixed_gain_replay_rejects_an_unobserved_start_and_gain_changes() -> None:
    sim = _plant()
    cmd = JointTargets("dog", ("neck",), effort=(0.02,))
    for start, second, reason in [
        (0.001, cmd, "in effect"),
        (0.0, JointTargets("dog", ("neck",), kp=(3.0,)), "gain setting"),
    ]:
        with pytest.raises(ValueError, match=reason):
            JointReplay.prepare(
                sim,
                capture_sha256="b" * 64,
                command_s=np.array([start, 0.005]),
                commands=[cmd, second],
                positions={"dog/neck": (np.array([0.01]), np.array([0.02]))},
            )


def test_calibration_assignments_are_local_and_unambiguous() -> None:
    with pytest.raises(ValueError):
        JointValue(joint="gripper/finger", property="damping", value=0.2)
    item = JointValue(joint="finger", property="armature", value=0.1)
    with pytest.raises(ValueError, match="only once"):
        DynamicsCalibration(
            schema_version=1,
            unit="fixture",
            model_sha256="a" * 64,
            fit_sha256=("b" * 64,),
            values=(item, item),
        )
