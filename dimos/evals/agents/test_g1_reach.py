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

"""Reach evaluations must write the same equivalent PD command as the runtime."""

import importlib.util
import json

import numpy as np
import pytest

if importlib.util.find_spec("holosoma_inference") is None:
    pytest.skip("Requires dimos[holosoma]", allow_module_level=True)
mujoco = pytest.importorskip("mujoco")
pytest.importorskip("pxr")

from dimos.control.holosoma.policy import JOINT_NAMES, KEYPOINT_NAMES, KeypointPoses, MotorTargets
from dimos.evals.agents import g1_reach
from dimos.evals.environments.g1_reach import ReachConfig, ReachRun
from dimos.evals.environments.lib.g1_plant import G1Plant
from dimos.memory.store.sqlite import SqliteStore


@pytest.fixture
def reach_motor_boundary(tmp_path, mocker, request):
    links = "".join(
        f'<body name="main/{name.removesuffix("_joint")}_link">'
        f'<joint name="main/{name}" range="-1 1" actuatorfrcrange="-10 10"/>'
        '<geom type="sphere" size="0.01" mass="1" contype="0" conaffinity="0"/></body>'
        for name in JOINT_NAMES
    )
    model = mujoco.MjModel.from_xml_string(
        '<mujoco><compiler angle="radian"/><option timestep="0.002"/>'
        '<worldbody><body name="main/pelvis"><freejoint/>'
        '<geom type="sphere" size="0.01" mass="1" contype="0" conaffinity="0"/>'
        '<body name="main/torso_link"/>'
        + links
        + '</body><body name="/apartment/tote_sand"/></worldbody></mujoco>'
    )
    data = mujoco.MjData(model)
    joints = [model.joint(f"main/{name}").id for name in JOINT_NAMES]
    bodies = tuple(model.body(f"main/{name}").id for name in KEYPOINT_NAMES)
    backend = mocker.Mock(model=model, data=data)

    def finish_after_one_write(*_):
        # A subsequent low pelvis sample ends the subject without a timed wait.
        data.qpos[2] = 0.4

    backend.advance.side_effect = finish_after_one_write
    plant = G1Plant(
        backend,
        model.jnt_qposadr[joints],
        model.jnt_dofadr[joints],
        bodies,
        "test",
        np.tile([-30.0, 30.0], (29, 1)),
        body=mocker.Mock(),
        scene=mocker.Mock(),
        control=mocker.Mock(),
    )
    checkpoint = tmp_path / "policy.onnx"
    checkpoint.write_bytes(b"not a neural model; inference boundary is mocked")
    mocker.patch.object(g1_reach.models, "model_path", return_value=checkpoint)
    tracker = mocker.patch.object(g1_reach, "Tracker").return_value
    tracker.contract.dof_names = JOINT_NAMES
    tracker.contract.default_joint_pos = np.zeros(29)
    compensate = getattr(request, "param", False)
    tracker.step.return_value = MotorTargets(
        np.full(29, 2.0),
        np.zeros(29),
        np.zeros(29),
        np.full(29, 20.0 if compensate else 2.0),
        np.full(29, 2.0 if compensate else 0.0),
    )
    mocker.patch.object(
        g1_reach, "KeypointKinematics"
    ).return_value.world.return_value = KeypointPoses(
        np.zeros((6, 3)), np.tile([1.0, 0, 0, 0], (6, 1))
    )
    mocker.patch.object(g1_reach, "hold_open_grippers", return_value=[])
    artifacts = {name: tmp_path / f"{name}.json" for name in ("manifest", "metrics")}
    artifacts["manifest"].write_text("{}")
    with SqliteStore(path=tmp_path / "recording.db") as store:
        yield ReachRun(
            mcp_url="",
            streams=(),
            artifacts=artifacts,
            plant=plant,
            store=store,
            settings=ReachConfig(initial_joint_noise_rad=0),
        )


@pytest.mark.parametrize("variant", ["global_mocap", "global_superodom"])
@pytest.mark.parametrize(
    "reach_motor_boundary,expected_effort,expected_velocity,expected_torque",
    [(False, 2.0, 0.0, 4.0), (True, 10.0, 5.0, 40.0)],
    indirect=["reach_motor_boundary"],
)
def test_reach_subject_preserves_requested_torque_at_motor_write(
    reach_motor_boundary, tmp_path, variant, expected_effort, expected_velocity, expected_torque
):
    env = reach_motor_boundary

    g1_reach.ReachSubject(variant=variant).run("motor bounds", env, tmp_path, timeout_s=10)

    env.plant.backend.advance.assert_called_once()
    command = env.plant.backend.advance.call_args.args[1][0]
    np.testing.assert_array_equal(command.position, np.ones(29))
    np.testing.assert_array_equal(command.effort, np.full(29, expected_effort))
    np.testing.assert_array_equal(command.velocity, np.full(29, expected_velocity))
    np.testing.assert_array_equal(
        np.array(command.kp) * command.position
        + np.array(command.kd) * command.velocity
        + command.effort,
        np.full(29, expected_torque),
    )
    first = next(iter(env.store.streams["reach"])).data
    assert first["raw_target"] == [2.0] * 29
    assert first["feedforward_effort"] == [expected_effort] * 29
    assert first["velocity_target"] == [expected_velocity] * 29
    manifest = json.loads(env.artifacts["manifest"].read_text())
    assert manifest["joint_target_encoding"] == "preserve_pd"


def test_reach_subject_rejects_unrepresentable_effort_before_motor_write(
    reach_motor_boundary, tmp_path
):
    env = reach_motor_boundary
    env.plant.backend.model.jnt_actfrcrange[1:] = [-1.0, 1.0]

    with pytest.raises(ValueError, match="effort/velocity command limits"):
        g1_reach.ReachSubject().run("motor bounds", env, tmp_path, timeout_s=10)

    env.plant.backend.advance.assert_not_called()
