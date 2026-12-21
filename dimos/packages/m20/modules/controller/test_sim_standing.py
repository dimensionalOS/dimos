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

import asyncio
from typing import Any

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

pytest.importorskip("mujoco._usd", reason="this MuJoCo cannot read a USD")
# The live loop scene is a data archive, over the hosted runner's pull cap.
pytestmark = pytest.mark.self_hosted

# Where the creep showed: the live loop's open-street spawn, on the street's ~1.8 deg cross slope.
SPOT = "dimpi5_loop/spawns/robot_open"


def test_a_standing_m20_stays_put_on_the_open_street_spawn(monkeypatch: Any) -> None:
    """Its controller twin standing at a zero command for 60 s of sim time, its wheels held by the real controller's zero_command: it rolled 1 m without. What is left (about 7 cm, 1.3 mm/s) is MuJoCo's soft contacts slipping on the slope, the world's pyramidal cone with no noslip iterations (noslip_iterations 10 leaves 0.1 mm)."""
    import mujoco

    from dimos.msgs.geometry_msgs.Quaternion import Quaternion
    from dimos.msgs.geometry_msgs.Vector3 import Vector3
    from dimos.msgs.sensor_msgs.Imu import Imu
    from dimos.msgs.sensor_msgs.JointState import JointState
    from dimos.packages.m20.modules.controller import sim as sim_module
    from dimos.packages.m20.modules.controller.sim import M20ControllerSim
    from dimos.packages.m20.utils.usd import m20_sim_usd
    from dimos.packages.sim2.protocols.scene import Environment
    from dimos.packages.sim2.protocols.sim import JointCommand, SimulatedRobot, compose_usds
    from dimos.packages.sim2_mujoco.modules.mujoco.backend import MujocoBackend
    from dimos.packages.sim2_mujoco.modules.mujoco.module import MujocoSimConfig
    from dimos.utils.data import LfsPath
    from dimos.utils.usd_utils.assets import resolve_usd_assets
    from dimos.utils.usd_utils.layers import usd_under_namespace

    environment = Environment(LfsPath("dimpi5_loop_live_local/scene.usda"), SPOT)
    scene, m20 = environment.usd(), m20_sim_usd()
    world = compose_usds(
        [
            (resolve_usd_assets(scene.usd, str(environment.path.parent)), None),
            (usd_under_namespace(resolve_usd_assets(m20.usd, str(m20.asset_root)), SPOT), SPOT),
        ]
    )
    pacing = {
        name: MujocoSimConfig.model_fields[name].default
        for name in ("speed", "max_burst_seconds", "resend_tolerance")
    }
    backend = MujocoBackend(world, [SimulatedRobot(SPOT, m20)], **pacing)
    model, data = backend.model, backend.data

    controller = M20ControllerSim(attached_to="main", instance_name="main/m20controllersim")
    controller._policy = sim_module.M20Policy(
        sim_module._policy_path(), sim_module._real_action_clip()
    )
    controller._body_from_imu = controller._imu_rotation()
    # its readings' freshness is judged on the sim's clock
    clock = [0.0]
    monkeypatch.setattr(sim_module.time, "time", lambda: clock[0])
    names = list(controller.config.joint_names)
    usd_joints = tuple(controller.usd_joint(name) for name in names)
    joints = [model.joint(f"{SPOT}/{joint}").id for joint in usd_joints]
    (base,) = [b for b in range(model.nbody) if model.body(b).name == f"{SPOT}/base_link"]
    kd = tuple(kd for _, kd in controller._gains.values())
    decimation = round(1 / controller.config.rate_hz / model.opt.timestep)

    def policy_step() -> None:
        clock[0] += 1 / controller.config.rate_hz
        controller._on_joint_state(
            JointState(
                ts=clock[0],
                name=names,
                position=data.qpos[model.jnt_qposadr[joints]].tolist(),
                velocity=data.qvel[model.jnt_dofadr[joints]].tolist(),
            )
        )
        w, x, y, z = data.xquat[base]
        world_from_imu = Rotation.from_quat([x, y, z, w]) * controller._body_from_imu
        gyro = world_from_imu.inv().apply(data.cvel[base][:3])
        asyncio.run(
            controller.handle_imu(
                Imu(
                    ts=clock[0],
                    angular_velocity=Vector3(*gyro),
                    orientation=Quaternion(*world_from_imu.as_quat()),
                )
            )
        )
        command = controller.act()
        assert command is not None or clock[0] == 1 / controller.config.rate_hz
        if command is None:
            return
        backend.apply(
            [
                JointCommand(
                    SPOT,
                    usd_joints,
                    position=tuple(command.position),
                    velocity=tuple(command.velocity),
                    effort=(0.0,) * len(names),
                    kp=tuple(controller._last_kp),
                    kd=kd,
                )
            ]
        )
        backend._apply_pending()

    def run(seconds: float) -> None:
        for step in range(round(seconds / model.opt.timestep)):
            if step % decimation == 0:
                policy_step()
            mujoco.mj_step(model, data)

    # it drops from the spawn point onto its wheels and settles, then stands for a minute
    try:
        run(5.0)
        settled = data.xpos[base].copy()
        run(60.0)
    finally:
        controller.stop()
        backend.close()
    drift = np.linalg.norm((data.xpos[base] - settled)[:2])
    assert drift < 0.1, f"it moved {drift * 100:.1f} cm in 60 s standing"
