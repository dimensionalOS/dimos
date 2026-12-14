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


"""Isolated commissioning with rendered RGB-D, compliant support and the real driver gains.

No HardwareModule is started. Drive the coordinator and a disconnected G1
writer on virtual clocks. The plant sees every low-level packet, including
the driver's independent stiffness ramp between inference ticks.
"""

import asyncio
from collections.abc import Callable
from contextlib import ExitStack
import importlib.util
from typing import Final
from unittest.mock import patch

import numpy as np
import pytest
from pytest_mock import MockerFixture
from scipy.spatial.transform import Rotation

if importlib.util.find_spec("holosoma_inference") is None:
    pytest.skip("Requires dimos[holosoma]", allow_module_level=True)
pytest.importorskip("pxr")
pytest.importorskip("mujoco")

import mujoco

from dimos.control.holosoma.models import model_path
from dimos.control.tasks.g1_holosoma_task.g1_holosoma_task import G1HolosomaTask
from dimos.evals.agents.lib.g1_coordinator import BodyFeedback, SteppedG1, body_command
from dimos.evals.environments.lib.g1_plant import G1Plant, apartment_plant
from dimos.evals.environments.lib.scene_rgbd import SceneRGBD
from dimos.manipulation.grasping.tote import TableFixture
from dimos.robot.unitree.g1.blueprints.basic.unitree_g1_sonic_wbc import unitree_g1_sonic_wbc
from dimos.robot.unitree.g1.body import G1Body
from dimos.robot.unitree.g1.test_wholebody_connection import _wire
from dimos.robot.unitree.g1.whole_body_coordinator import G1Dex1MotorCoordinator
from dimos.robot.unitree.g1.workspace import WorkspaceVision, simulated_calibration
from dimos.sim2.projection import wall_stamp
from dimos.simulation.scenes.kitchen_living.optics import OpticalNoise
from dimos.simulation.scenes.kitchen_living.table import REHEARSAL

_POLICY: Final = "holosoma_global_mocap"


def _support(plant: G1Plant, cradle: bool) -> Callable[[float, mujoco.MjData], None]:
    """Start with feet tangent to the floor. Apply only external forces after release."""
    model, data = plant.backend.model, plant.backend.data
    pelvis = plant.body_ids[0]
    joint = model.body_jntadr[pelvis]
    assert joint >= 0 and model.jnt_type[joint] == mujoco.mjtJoint.mjJNT_FREE
    q, v = model.jnt_qposadr[joint], model.jnt_dofadr[joint]
    mujoco.mj_forward(model, data)
    soles = []
    for side in ("left", "right"):
        ankle = model.body(f"main/{side}_ankle_roll_link").id
        for g in np.flatnonzero(model.geom_bodyid == ankle):
            if model.geom_contype[g] or model.geom_conaffinity[g]:
                assert model.geom_type[g] == mujoco.mjtGeom.mjGEOM_SPHERE
                soles.append(data.geom_xpos[g, 2] - model.geom_size[g, 0])
    data.qpos[q + 2] -= min(soles)
    mujoco.mj_forward(model, data)
    origin = data.qpos[q : q + 3].copy()
    upright = Rotation.from_quat(data.qpos[q + 3 : q + 7], scalar_first=True)
    weight = model.body_subtreemass[pelvis] * 9.81

    def support(_: float, current: mujoco.MjData) -> None:
        offset = origin - current.qpos[q : q + 3]
        velocity = current.qvel[v : v + 3]
        if not cradle:
            current.xfrc_applied[pelvis, 2] = max(
                0, 0.75 * weight + 10000 * offset[2] - 300 * velocity[2]
            )
            return
        force = offset * [3500, 3500, 18000] - velocity * [230, 230, 520]
        force[2] = max(0, force[2] + 0.55 * weight)
        current.qfrc_applied[v : v + 3] = force
        orientation = Rotation.from_quat(current.qpos[q + 3 : q + 7], scalar_first=True)
        error = (orientation.inv() * upright).as_rotvec()
        current.qfrc_applied[v + 3 : v + 6] = 680 * error - 45 * current.qvel[v + 3 : v + 6]

    support(0, data)
    return support


@pytest.mark.self_hosted
@pytest.mark.parametrize("cradle", [False, True], ids=["vertical-tether", "supported-stance"])
def test_supported_standing_at_the_motor_boundary(cradle: bool, mocker: MockerFixture) -> None:
    if not model_path("global_mocap").exists():
        pytest.skip("Requires the GlobalMocap checkpoint")
    blueprint = unitree_g1_sonic_wbc.solidify(
        choices={
            "backend": "real",
            "policy": _POLICY,
            "commissioning": "supported_stand",
            "workspace_camera": "stream",
            "recording": "on",
        }
    )
    config = {c.module: c.kwargs for c in blueprint.active_blueprints}
    coordinator = G1Dex1MotorCoordinator(**config[G1Dex1MotorCoordinator])
    body = G1Body(**config[G1Body])
    assert body.config.commissioning == "supported_stand"
    assert body.config.soft_start_seconds >= 3.0
    bus = _wire(body, body.config.soft_start_seconds)
    ownership = mocker.patch.object(body, "_release_sport_mode")
    mocker.patch.object(body, "_on_loop")  # no background event loop on a stepped clock
    body._mode_machine_verified = body._connected = True
    coordinator.stand_body = body
    with ExitStack() as stack:
        stack.callback(body.stop)
        runner = stack.enter_context(asyncio.Runner())
        plant = apartment_plant(
            stack, workspace=True, policy=_POLICY, table_fixture=REHEARSAL, locomotion="sonic"
        )
        backend = plant.backend
        io = SteppedG1(stack, backend, coordinator)
        stack.enter_context(patch("time.time", io.seconds))
        backend.wall_origin_ns = round(io.stamp * 1e9)
        task = coordinator.get_task(_POLICY)
        assert isinstance(task, G1HolosomaTask) and task.preview and task.preview.body is body
        assert not task.config.simulation and task.config.root_source == "workspace"
        feedback = BodyFeedback(stack, plant.body, backend)
        noise = OpticalNoise(seed=74, jitter_px=0.06, depth_sigma_m=0.0014, missing_fraction=0.07)
        camera = SceneRGBD(stack, backend.model, noise)
        layout = TableFixture.model_validate_json(REHEARSAL.read_bytes())
        vision = WorkspaceVision(
            simulated_calibration(layout),
            layout,
            task.config.pelvis_frame,
            camera.info,
            world_frame=task.config.root_frame,
        )
        data = backend.data
        data.qpos[plant.joint_q] = task.default_q
        data.qvel[:] = 0
        support = _support(plant, cradle)
        pending = None
        activate = 238
        previous = task.default_q
        for i in range(activate + 1 + 1300):
            frame = backend.frame()
            stamp = wall_stamp(frame)
            assert stamp is not None
            io.stamp = body._state_received_at = stamp
            assert body._low_state is not None
            for motor, pos, vel in zip(
                body._low_state.motor_state,
                data.qpos[plant.joint_q],
                data.qvel[plant.joint_v],
                strict=True,
            ):
                motor.q, motor.dq = pos, vel
            joints, imu = feedback.read(frame, stamp)
            imu.frame_id = task.config.pelvis_frame
            hands = io.hands(frame, measured=True)
            prior, pending = pending, None
            # 30 Hz RGB-D, delivered one policy tick after capture.
            if i * 3 // 5 > (i - 1) * 3 // 5:
                rgb, depth = camera.capture(data, stamp)
                pending = vision.observe(
                    rgb, depth, imu, joints, hands["left"], hands["right"]
                ).odometry
            io.publish_sensors(joints, imu, prior)
            cmd = io.tick()
            assert io.write_hands(required=False) == {}
            if i == 4:
                assert coordinator.task_invoke(_POLICY, "arm")
            if i == activate:
                assert coordinator.task_invoke(_POLICY, "activate"), task.status()
                ownership.assert_called_once_with(check_only=True)
            if i <= activate:
                assert cmd is None and not bus.frames
                data.time += 0.02  # still secured in the initial fixture
                continue
            if task.fault_reason:
                assert cmd is None and not cradle and "stationary" in task.fault_reason
                assert not coordinator.task_invoke(_POLICY, "engage_policy")
                break
            assert cmd is not None
            if i == activate + 1050:
                assert not coordinator.task_invoke(_POLICY, "engage_policy")
            if i == activate + 1051:
                assert coordinator.task_invoke(_POLICY, "engage_policy"), task.status()
            assert np.max(np.abs(cmd.q - previous)) < 0.01
            previous = np.asarray(cmd.q)
            runner.run(body.handle_motor_command(cmd))
            for substep in range(10):
                if substep:
                    body._state_received_at = stamp + substep * 0.002
                    body._publish_latest_command(body._state_received_at)
                assert len(bus.frames) == (i - activate - 1) * 10 + substep + 1
                cmd.q, cmd.dq, cmd.kp, cmd.kd, cmd.tau = np.asarray(bus.frames[-1]).T
                backend.advance(1, [body_command(cmd)], on_substep=support)
                if cradle:
                    assert np.max(np.abs(data.qvel[plant.joint_v])) <= 0.5
                    assert (
                        np.max(np.abs(data.qfrc_actuator[plant.joint_v]) / task.effort_bounds[:, 1])
                        <= 0.75
                    )
        if cradle:
            assert task.status()["preview"]["stage"] == "tracking"
            assert len(bus.frames) == 13000
        else:
            assert 0 < len(bus.frames) < 500 and task.fault_reason
        coordinator.set_estop(True)
        body.halt()
        assert not task.can_command()
        assert all(m[2] == 0 and m[3] > 0 and m[4] == 0 for m in bus.frames[-1])
