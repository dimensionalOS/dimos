# Copyright 2027 Dimensional Inc.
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

"""Fit through the same command path and reload on the compiled Sim2 plant."""

from contextlib import closing
from hashlib import sha256
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

pytest.importorskip("pxr")
pytest.importorskip("mujoco._usd", exc_type=ModuleNotFoundError)

from dimos.robot.assets.model import UsdModel
from dimos.sim2.physics.backend.mujoco.backend import MujocoBackend
from dimos.sim2.projection import JointTargets
from dimos.sim2.utils.devices import SimulatedRobot
from dimos.sysid.calibration import Calibration, Value
from dimos.sysid.frames import FrameMotion
from dimos.sysid.identification import Parameter, identify, score
from dimos.sysid.mujoco import MeasuredFrame, Motion, Translation
from dimos.utils.usd_utils.layers import usd_under_namespace

SIM2 = Path(__file__).parents[1] / "sim2"


def _plant(mount: str, profile: Calibration | None = None) -> MujocoBackend:
    device = UsdModel.from_file(SIM2 / "fixtures/toy.usda")
    scene = UsdModel.from_layer(usd_under_namespace(device.usd, mount))
    return MujocoBackend(
        scene, [SimulatedRobot(mount, device)], calibration={mount: profile} if profile else {}
    )


def _motion(plant: MujocoBackend, reference: MujocoBackend, effort: float) -> Motion:
    plant.reset()
    reference.reset()
    commands = [JointTargets("dog", ("neck",), effort=(u,)) for u in (effort, -effort, 0.0)]
    q = []
    idx = reference.model.joint("dog/neck").qposadr[0]
    for command in commands:
        for i in range(10):
            reference.advance(1, [command] if i == 0 else [])
            q.append(reference.data.qpos[idx])
    # Off-grid second command takes effect on step 10. The encoder has its own clock.
    dt = plant.timestep
    obs = np.array([1.0, 4.5, 6.0, 9.2, 10.0, 11.0, 16.0, 21.3, 25.0, 30.0])
    values = np.interp(obs, np.arange(1, 31), q)
    return Motion.from_sim2(
        plant,
        mount="dog",
        capture_sha256=sha256(values.tobytes()).hexdigest(),
        command_ns=np.array([-1_000_000, 18_500_000, 40_000_000]),
        commands=commands,
        positions={"dog/neck": (obs * dt, values)},
    )


def test_damping_transfers_across_mounts_and_predicts_a_different_motion() -> None:
    with closing(_plant("dog")) as nominal, closing(_plant("dog")) as reference:
        prior = float(nominal.model.joint("dog/neck").damping[0])
        reference.model.joint("dog/neck").damping[0] = 0.045
        train = _motion(nominal, reference, 0.02)
        test = _motion(nominal, reference, -0.035)
        fit = identify([train], [Parameter(("neck",), "damping", 0.02, 0.0, 0.1)], unit="dog")
        profile = fit.calibration
        assert profile.values[0].value == pytest.approx(0.045, rel=1e-4)
        assert score([test], profile)["dog/neck"] < score([test])["dog/neck"] * 1e-4
        assert nominal.model.joint("dog/neck").damping[0] == prior
        with closing(_plant("other", profile)) as other:
            assert other.model.joint("other/neck").damping[0] == profile.values[0].value
            assert other.applied["other"][0].target == "other/neck"
        with pytest.raises(ValueError, match="different model"):
            _plant("dog", profile.model_copy(update={"model_revision": profile.model_revision + 1}))


def test_fixed_gain_replay_requires_an_observed_start_and_consistent_gains() -> None:
    cmd = JointTargets("dog", ("neck",), effort=(0.02,))
    with closing(_plant("dog")) as sim:
        for start, second, reason in [
            (1_000_000, cmd, "in effect"),
            (0, JointTargets("dog", ("neck",), kp=(3.0,)), "gain setting"),
        ]:
            with pytest.raises(ValueError, match=reason):
                Motion.from_sim2(
                    sim,
                    mount="dog",
                    capture_sha256="b" * 64,
                    command_ns=np.array([start, 5_000_000]),
                    commands=[cmd, second],
                    positions={"dog/neck": (np.array([0.01]), np.array([0.02]))},
                )


def test_usd_crate_replay_uses_the_same_friction_on_the_live_and_offline_plant() -> None:
    path = SIM2 / "physics/backend/mujoco/assets/scene.usda"
    scene = UsdModel.from_file(path)
    truth = UsdModel.from_layer(
        path.read_text().replace(
            "float physics:dynamicFriction = 1", "float physics:dynamicFriction = 0.31"
        )
    )
    surfaces = ("/scene/Geometry/floor", "/scene/Geometry/crate/crate_box")
    with closing(MujocoBackend(scene)) as plant, closing(MujocoBackend(truth)) as reference:
        plant.data.qvel[0] = reference.data.qvel[0] = 1.5
        samples = []
        for _ in range(400):
            reference.step()
            samples.append(reference.data.qpos[0])
        x = np.array(samples)
        times = np.arange(1, len(x) + 1) * plant.timestep
        motion = Motion(
            plant.model,
            plant.data,
            np.empty((len(x), 0)),
            {Translation(plant.root_ids[0], "x"): (times, x)},
            model_revision=plant.calibration_revision(""),
            capture_sha256=sha256(x.tobytes()).hexdigest(),
        )
        profile = identify(
            [motion], [Parameter(surfaces, "sliding_friction", 0.5, 0.1, 1.0)], unit="floor"
        ).calibration
        assert profile.values[0].value == pytest.approx(0.31, abs=1e-3)
        reference.reset()
        reference.data.qvel[0] = -1.0
        reference.advance(400)
        expected = reference.data.qpos[0]
    with (
        closing(MujocoBackend(calibration={"": profile})) as live,
        closing(MujocoBackend(scene, calibration={"": profile})) as offline,
    ):
        live.load(scene, 2_000_000)
        live.data.qvel[0] = offline.data.qvel[0] = -1.0
        for _ in range(400):
            live.step()
        offline.advance(400)
        assert live.applied == offline.applied
        assert live.model.geom("/scene/Geometry/shelf/shelf_box").friction[0] == 1
        np.testing.assert_array_equal(live.data.qpos, offline.data.qpos)
        assert live.data.qpos[0] == pytest.approx(expected, abs=1e-3)


def test_command_at_22_ms_reaches_the_eleventh_boundary() -> None:
    with closing(_plant("dog")) as sim:
        commands = [JointTargets("dog", ("neck",), effort=(u,)) for u in (0.02, -0.02)]
        motion = Motion.from_sim2(
            sim,
            mount="dog",
            capture_sha256="b" * 64,
            command_ns=np.array([0, 22_000_000]),
            commands=commands,
            positions={"dog/neck": (np.array([0.024]), np.array([0.0]))},
        )
        np.testing.assert_array_equal(motion.controls[:, 0], [0.02] * 11 + [-0.02])


def test_native_servo_and_effort_commands_require_separate_windows() -> None:
    with closing(MujocoBackend(UsdModel.from_file(SIM2 / "fixtures/pushers.usda"))) as sim:
        joint = sim.driven_joint_ids[0]
        with pytest.raises(ValueError, match="actuator mode"):
            Motion.from_sim2(
                sim,
                capture_sha256="b" * 64,
                command_ns=np.array([0, 20_000_000]),
                commands=[
                    JointTargets("", (joint,), position=(0.01,)),
                    JointTargets("", (joint,), effort=(0.02,)),
                ],
                positions={joint: (np.array([0.04]), np.array([0.0]))},
            )


def test_local_collider_paths_follow_the_device_to_another_mount() -> None:
    with closing(_plant("dog")) as nominal:
        profile = Calibration(
            schema_version=1,
            unit="dog",
            model_revision=nominal.calibration_revision("dog"),
            fit_sha256=("b" * 64,),
            values=(
                Value(target="toy/Geometry/base/Box", property="sliding_friction", value=0.37),
            ),
        )
    with closing(_plant("other", profile)) as plant:
        assert plant.model.geom("/other/toy/Geometry/base/Box").friction[0] == 0.37


def test_measured_tilt_affects_only_the_selected_sim2_mount() -> None:
    scene = UsdModel.from_file(SIM2 / "fixtures/pushers.usda")
    with closing(MujocoBackend(scene)) as sim, closing(MujocoBackend(scene)) as reference:
        right, _, left, _ = sim.driven_joint_ids
        command = JointTargets("", (right,), position=(0.0,))
        times = np.array([0.0, 0.1])
        tilt = Rotation.from_euler("y", [[0.5], [0.5]])
        zeros = np.zeros((2, 3))
        frame = FrameMotion(times, tilt, zeros, zeros, zeros)

        # A uniformly tilted world gives the same right slider trajectory.
        reference.model.opt.gravity[:] = tilt[0].inv().apply(reference.model.opt.gravity)
        reference.advance(50, [command])
        expected = reference.data.joint(right).qpos.copy()
        assert expected[0] > 0
        motion = Motion.from_sim2(
            sim,
            capture_sha256="b" * 64,
            command_ns=np.array([0]),
            commands=[command],
            positions={right: (times[1:], expected), left: (times[1:], np.zeros(1))},
            simulate=MeasuredFrame("world/world/right_mount", frame),
        )
        assert score([motion]) == pytest.approx({right: 0.0, left: 0.0}, abs=1e-12)
