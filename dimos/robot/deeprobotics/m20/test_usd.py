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

import mujoco
import pytest

pytest.importorskip("pxr")
pytest.importorskip("mujoco._usd")
pytest.importorskip("onnxruntime")

from dimos.core.hardware_module import hardware_usd
from dimos.robot.assets.usd_utils.assets import resolve_usd_assets
from dimos.robot.assets.usd_utils.layers import usd_under_namespace
from dimos.robot.assets.usd_utils.skeleton import usd_skeleton_problems
from dimos.robot.deeprobotics.m20.sim2 import M20_MOUNTS, M20_USD, m20_drives
from dimos.sim2.mujoco.drives import usd_drives, usd_with_mjc_servos
from dimos.sim2.mujoco.world import compile_world
from dimos.sim2.scene import layer_file
from dimos.sim2.sim import SimulatedRobot, compose_usds
from dimos.simulation.m20_sim.policy import M20Policy


def test_the_layer_carries_the_gains_the_policy_runs_on() -> None:
    assert usd_drives(M20_USD.usd, M20_USD.asset_root) == {
        joint: pytest.approx(gains) for joint, gains in m20_drives().items()
    }


def test_the_usd_is_a_skeleton_and_each_mount_is_a_frame() -> None:
    assert usd_skeleton_problems(M20_USD) == []
    assert set(M20_MOUNTS) <= hardware_usd(M20_USD, {}, M20_MOUNTS).frame_names()


def test_the_m20_stands_on_its_drives_in_mujoco() -> None:
    from dimos.sim2.mujoco.test_backend import _scene

    m20 = usd_under_namespace(resolve_usd_assets(M20_USD.usd, str(M20_USD.asset_root)), "scene/m20")
    composed = compose_usds([(_scene(m20=(0.0, 0.0, -0.5)).usd, None), (m20, "scene/m20")])
    world = layer_file(usd_with_mjc_servos(composed.usd), "m20")
    model = compile_world(world, [SimulatedRobot("m20", M20_USD)]).compile()
    assert "m20/imu_site" in {model.site(i).name for i in range(model.nsite)}
    data = mujoco.MjData(model)
    for joint, target in zip(M20Policy.joint_names, M20Policy.default_pose, strict=True):
        data.qpos[model.joint(f"m20/{joint}").qposadr[0]] = target
        data.actuator(f"m20/{joint}").ctrl = target
    for _ in range(int(2.0 / model.opt.timestep)):
        mujoco.mj_step(model, data)
    base = data.body("m20/base_link")
    up = base.xmat.reshape(3, 3)[:, 2]
    assert 0.3 < base.xpos[2] < 0.6 and up[2] > 0.99, (base.xpos, up)
