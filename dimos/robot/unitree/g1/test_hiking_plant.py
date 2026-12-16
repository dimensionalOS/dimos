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

"""Closed-loop Hiking on a free-floating Sim2 G1 with both Dex1 hands."""

import asyncio
from contextlib import ExitStack
import os
from unittest.mock import Mock, PropertyMock

import numpy as np
import pytest
from pytest_mock import MockerFixture

if not os.environ.get("DIMOS_HIKING_CHECKPOINTS"):
    pytest.skip("Set DIMOS_HIKING_CHECKPOINTS to the pinned exports", allow_module_level=True)

pytest.importorskip("mujoco._usd", exc_type=ModuleNotFoundError)
pytest.importorskip("pxr")
pytest.importorskip("onnxruntime")

import mujoco

from dimos.control._control_test_helpers import LocalTransport
from dimos.control.contract.limits import PD_INTERFACES
from dimos.control.coordinator import TaskConfig
from dimos.control.tick_loop import TickLoop
from dimos.hardware.end_effectors.unitree.dex1.sim import Dex1Sim
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.raw.control_msgs.ActionCommand import ActionCommand
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.protocol.rpc.spec import RPCSpec
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.dex1_body_sim import G1Dex1BodySim
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import G1WholeBodyConnectionConfig
from dimos.robot.unitree.g1.hiking_depth import HikingDepthRenderer, hiking_sim_camera
from dimos.robot.unitree.g1.hiking_sim import HikingMujocoBackend
from dimos.robot.unitree.g1.whole_body_coordinator import G1HikingMotorCoordinator
from dimos.sim2.description import compose_usds
from dimos.sim2.sensors.camera.module import SimDepthCameraModule
from dimos.sim2.sensors.sampling import Acquisition
from dimos.utils.usd_utils.frames import usd_with_frame_names

pytestmark = pytest.mark.self_hosted

_FLOOR = """#usda 1.0
(
    defaultPrim = "world"
    metersPerUnit = 1
    upAxis = "Z"
)
def Xform "world"
{
    def Xform "main" {}
    def Plane "floor" (apiSchemas = ["PhysicsCollisionAPI"])
    {
        uniform token axis = "Z"
        double length = 10
        double width = 10
    }
    {stairs}
}
"""


def _course(steps: int) -> str:
    """Stack 12 cm slabs with 32 cm treads, a 1 m approach and a long landing."""
    slabs = []
    for i in range(steps):
        x = 1.0 + 0.32 * i
        slabs.append(f"""
    def Cube "stair_{i}" (apiSchemas = ["PhysicsCollisionAPI"])
    {{
        double size = 1
        double3 xformOp:translate = ({(x + 5) / 2}, 0, {(i + 0.5) * 0.12})
        double3 xformOp:scale = ({5 - x}, 4, 0.12)
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
    }}
    """)
    return usd_with_frame_names(
        _FLOOR.replace("{stairs}", "".join(slabs)), "", {"world/main": "main"}
    )


class _LocalRPC(Mock, RPCSpec):
    """Keep module lifecycle calls in process."""


@pytest.mark.parametrize("delay_ms", [0, 4, 8, 12, 16, 20], ids=lambda ms: f"{ms}ms")
@pytest.mark.parametrize("risers", [0, 4], ids=["flat", "upstairs"])
def test_hiking_stand_walk_stop(mocker: MockerFixture, risers: int, delay_ms: int) -> None:
    _trial(mocker, risers, delay_ms, stand_ticks=50, drive_ticks=300, settle_ticks=200)


@pytest.mark.parametrize("delay_ms", [0, 8, 20], ids=lambda ms: f"{ms}ms")
def test_hiking_long_idle_then_drive(mocker: MockerFixture, delay_ms: int) -> None:
    """Catch slow sole slip and late motor targets after waiting for the operator."""
    _trial(mocker, 0, delay_ms, stand_ticks=1000, drive_ticks=100, settle_ticks=500)


def _trial(
    mocker: MockerFixture,
    risers: int,
    delay_ms: int,
    *,
    stand_ticks: int,
    drive_ticks: int,
    settle_ticks: int,
) -> None:
    """Only motor feedback, IMU, rendered depth and Twist reach the coordinator."""
    with ExitStack() as stack:
        body = G1Dex1BodySim(
            instance_name="main/g1dex1bodysim",
            attached_to="main",
            kp=None,
            kd=None,
            rpc_transport=_LocalRPC,
        )
        stack.callback(body.stop)
        robots = [body.simulated_robot()]
        floor = _course(risers)
        parts = [(floor, None), (body.local_usd(), body.attached_to())]
        for side in ("left", "right"):
            hand = Dex1Sim(
                instance_name=f"main/{side}_hand/dex1sim",
                attached_to=f"{side}_hand",
                side=side,
                source=f"{side}_dex1",
                rpc_transport=_LocalRPC,
            )
            stack.callback(hand.stop)
            robots.append(hand.simulated_robot())
            parts.append((hand.local_usd(), hand.attached_to()))

        (atom,) = hiking_sim_camera(body.mounts.camera.name).blueprints
        camera = SimDepthCameraModule(
            instance_name="main/camera/simdepthcameramodule", rpc_transport=_LocalRPC, **atom.kwargs
        )
        stack.callback(camera.stop)
        parts.append((camera.local_usd(), camera.attached_to()))
        scene = compose_usds(parts)
        backend = HikingMujocoBackend(scene, robots)
        stack.callback(backend.close)
        assert backend.root_ids == ("main/base_link",)
        lens = camera.camera_config(camera.config.renderer_name)
        renderer = HikingDepthRenderer()
        stack.callback(renderer.close)
        renderer.load(scene, (lens,))
        cadence = Acquisition(lens.hz)

        # Step the coordinator and task arbitration once per 20 ms of physics.
        # Both Sim2 sensor messages use the same acquisition clock.
        backend.wall_origin_ns = 10_000_000_000
        clock = mocker.patch("time.perf_counter", return_value=10.0)
        mocker.patch("time.monotonic", side_effect=lambda: clock.return_value)
        mocker.patch.object(TickLoop, "start")
        mocker.patch.object(TickLoop, "is_running", new_callable=PropertyMock, return_value=True)
        coordinator = G1HikingMotorCoordinator(
            instance_name="main/ControlCoordinator",
            rpc_transport=_LocalRPC,
            tick_rate=50,
            connections=[
                G1WholeBodyConnectionConfig(
                    imu_frame=body.body_frame,
                    joint_commands={name: PD_INTERFACES for name in G1_JOINT_NAMES},
                )
            ],
            tasks=[
                TaskConfig(
                    name="hiking",
                    type="g1_hiking",
                    joint_names=G1_JOINT_NAMES,
                    auto_start=True,
                    params={"simulation": True},
                )
            ],
        )
        for port in (*coordinator.inputs, *coordinator.outputs):
            coordinator.set_transport(port, LocalTransport())
        body.set_transport("joint_state", coordinator.g1_joint_state.transport)
        body.set_transport("imu", coordinator.g1_imu.transport)
        body.set_transport("actions", LocalTransport())
        commands: list[MotorCommandArray] = []
        actions: list[ActionCommand] = []
        stack.callback(coordinator.g1_motor_command.subscribe(commands.append))
        stack.callback(body.actions.subscribe(actions.append))
        stack.callback(coordinator.stop)
        coordinator.start()
        assert coordinator._tick_loop is not None
        steps = round(0.02 / backend.timestep)
        assert steps * backend.timestep == pytest.approx(0.02)

        lag = round(delay_ms * 0.001 / backend.timestep)
        assert lag * backend.timestep == pytest.approx(delay_ms * 0.001)
        model = backend.model
        joints = [model.joint(f"main/{body.usd_joint(n)}").id for n in G1_JOINT_NAMES]
        dofs = model.jnt_dofadr[joints]
        ratings = model.jnt_actfrcrange[joints, 1]
        peak_torque = 0.0
        peak_request = 0.0
        peak_arrival_error = 0.0

        def measure(_time: float, data: mujoco.MjData) -> None:
            nonlocal peak_torque
            peak_torque = max(
                peak_torque, float(np.max(np.abs(data.qfrc_actuator[dofs]) / ratings))
            )

        walk, stop = stand_ticks, stand_ticks + drive_ticks
        trajectory = np.empty((stop + settle_ticks, 3))
        idle_heading = np.empty(walk)
        for tick in range(len(trajectory)):
            sample = backend.frame()
            body._world.apply(sample)
            clock.return_value = body._world.time
            body._publish_reading(body._imu_in_body)
            if cadence.due(sample.header):
                _, depth = renderer.render(sample, (lens.frame_id,))[lens.frame_id]
                image = Image.from_numpy(depth, ImageFormat.DEPTH, lens.frame_id, body._world.time)
                coordinator.depth_image.transport.publish(image)
            speed = 0.45 if walk <= tick < stop else 0.0
            coordinator.twist_command.transport.publish(Twist(linear=[speed, 0.0, 0.0]))
            coordinator._tick_loop._tick()
            assert len(commands) == 1, (tick, coordinator.task_invoke("hiking", "status"))
            command = commands.pop()
            asyncio.run(body.handle_motor_command(command))
            (action,) = actions
            actions.clear()
            # Keep the previous motor command active while the next travels.
            if lag:
                backend.advance(lag, on_substep=measure)
            # Score the discrepancy the hardware guard would see at arrival.
            measured = backend.data.qpos[model.jnt_qposadr[joints]]
            peak_arrival_error = max(
                peak_arrival_error, float(np.max(np.abs(command.q - measured)))
            )
            backend.apply_action(action.joint_commands, [])
            backend.advance(steps - lag, on_substep=measure)
            status = coordinator.task_invoke("hiking", "status")
            assert status["depth_ready"] and status["fault_reason"] is None, (tick, status)
            peak_request = max(peak_request, status["effort_fraction"])

            # Ground truth is reserved for scoring after each control interval.
            pelvis = backend.data.body("main/pelvis")
            trajectory[tick] = pelvis.xpos
            if tick < walk:
                idle_heading[tick] = np.arctan2(pelvis.xmat[3], pelvis.xmat[0])
            assert pelvis.xpos[2] > 0.6 and pelvis.xmat[8] > 0.8, (tick, pelvis.xpos.copy())

        start, braking = trajectory[walk - 1], trajectory[stop - 1]
        distance = braking[0] - start[0]
        rise = trajectory[-1, 2] - start[2]
        overshoot = np.max(trajectory[stop:, 0]) - braking[0]
        drift = np.ptp(trajectory[-100:, :2], axis=0).max()
        yaw = float(np.rad2deg(np.max(np.abs(idle_heading))))
        print(
            f"Hiking {risers} risers, {delay_ms} ms delay, walked {distance:.3f} m, climbed {rise:.3f} m, "
            f"stop overshoot {overshoot:.3f} m, drift over final 2 s {drift:.3f} m, "
            f"peak idle yaw {yaw:.2f} deg, peak error at arrival {peak_arrival_error:.3f} rad, "
            f"peak requested {peak_request:.2%} of task effort, "
            f"peak simulated {peak_torque:.2%} of joint rating"
        )
        assert peak_arrival_error <= 0.45
        assert 0 < peak_torque <= 1.0 + 1e-6
        assert 0 < peak_request <= 0.75 + 1e-6
        assert np.max(np.linalg.norm(trajectory[:walk, :2], axis=1)) < 0.1
        assert yaw < 5
        assert distance > (2.2 if drive_ticks == 300 else 0.7)
        assert rise == pytest.approx(risers * 0.12, abs=0.07)
        assert overshoot < 0.6
        assert drift < 0.1
