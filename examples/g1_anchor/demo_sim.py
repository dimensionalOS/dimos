# Copyright 2025-2026 Dimensional Inc.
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


"""Exercise an installed Anchor task on the Sim2 G1, in its own local evaluation process."""

from __future__ import annotations

import argparse
from collections.abc import Callable
from contextlib import ExitStack
from pathlib import Path
import time
from unittest.mock import patch

import glfw  # type: ignore[import-untyped]
import mujoco as mj
import numpy as np

import dimos
from dimos.control._control_test_helpers import LocalTransport
from dimos.control.connection.connection_module import ConnectionConfig
from dimos.control.contract.limits import PD_INTERFACES
from dimos.control.coordinator import TaskConfig
from dimos.control.tasks.g1_anchor_task.task import AnchorTask
from dimos.evals.agents.lib.g1_coordinator import BodyFeedback
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.robot.unitree.g1.body_sim import G1BodySim
from dimos.robot.unitree.g1.config import G1_JOINT_NAMES
from dimos.robot.unitree.g1.effectors.low_level.groot_wholebody import G1WholeBodyConnectionConfig
from dimos.robot.unitree.g1.whole_body_coordinator import G1MotorCoordinator
from dimos.sim2.description import compose_usds
from dimos.sim2.physics.mujoco import MujocoBackend
from dimos.sim2.projection import JointTargets, wall_stamp

DT = 1.0 / AnchorTask.control_rate_hz
Velocity = tuple[float, float, float]


def coordinator(runtime: Path) -> G1MotorCoordinator:
    body = G1WholeBodyConnectionConfig(imu_frame="scene/main/base_link")
    body.joint_commands = {name: PD_INTERFACES for name in G1_JOINT_NAMES}
    connection = ConnectionConfig(**body.model_dump(include=set(ConnectionConfig.model_fields)))
    config = TaskConfig(
        name="anchor",
        type="g1_anchor",
        priority=50,
        auto_start=True,
        joint_names=list(G1_JOINT_NAMES),
        params=dict(simulation=True, runtime=str(runtime.resolve())),
    )
    return G1MotorCoordinator(
        instance_name="ControlCoordinator",
        tick_rate=AnchorTask.control_rate_hz,
        feedback_clock="g1",
        connections=[connection],
        tasks=[config],
    )


class Trial:
    """One encoder/IMU pair → coordinator → one 20 ms interval on the Sim2 plant."""

    def __init__(self, resources: ExitStack, controller: G1MotorCoordinator) -> None:
        self.controller = controller
        # Same process-local acquisition clock as SteppedG1. Wall timings below
        # use the unmodified high-resolution nanosecond clock.
        self.clock = 10.0
        resources.enter_context(patch("time.perf_counter", self.seconds))
        resources.enter_context(patch("time.monotonic", self.seconds))
        resources.callback(controller.stop)
        for port in [*controller.inputs, *controller.outputs]:
            controller.set_transport(port, LocalTransport())
        self.commands: list[MotorCommandArray] = []
        resources.callback(controller.g1_motor_command.subscribe(self.commands.append))
        controller.start()
        task = controller._whole_body_task
        assert isinstance(task, AnchorTask)
        self.task = task
        policy = self.task.policy
        body = G1BodySim(
            instance_name="scene/main/g1bodysim",
            attached_to="main",
            plant="model15",
            kp=policy.kp,
            kd=policy.kd,
        )
        resources.callback(body.stop)
        scene = (Path(dimos.__file__).parent / "sim2/mujoco/assets/scene.usda").read_text()
        scene = scene.replace(
            'def Scope "Geometry"', 'def Xform "main" {}\n    def Scope "Geometry"', 1
        )
        world = compose_usds([(scene, None), (body.local_usd(), "scene/main")])
        self.backend = MujocoBackend(world, [body.simulated_robot()])
        resources.callback(self.backend.close)
        self.model, self.data = self.backend.model, self.backend.data
        self.names = tuple(name.split("/")[1] + "_joint" for name in G1_JOINT_NAMES)
        # Spawn only. Subsequent physics writes are the published motor targets.
        indices = [self.model.joint(f"scene/main/{name}").qposadr[0] for name in self.names]
        self.pelvis = self.data.body("scene/main/pelvis")
        root = self.model.jnt_qposadr[self.model.body_jntadr[self.pelvis.id]]
        self.data.qpos[indices] = policy.default_angles
        self.data.qpos[root : root + 7] = [0.0, 0.0, 0.80, 1.0, 0.0, 0.0, 0.0]
        mj.mj_forward(self.model, self.data)
        self.data.qpos[root + 2] += (
            0.0355 - self.data.body("scene/main/left_ankle_roll_link").xpos[2]
        )
        mj.mj_forward(self.model, self.data)
        self.sensors = BodyFeedback(resources, body, self.backend)

    def seconds(self) -> float:
        return self.clock

    def observe(self, drive: Velocity | None) -> None:
        self.clock = 10.0 + self.data.time
        if drive is not None:
            vx, vy, yaw = drive
            self.controller.twist_command.transport.publish(
                Twist(linear=[vx, vy, 0.0], angular=[0.0, 0.0, yaw])
            )
        observation = self.backend.frame()
        stamp = wall_stamp(observation)
        assert stamp is not None
        js, imu = self.sensors.read(observation, stamp)
        self.commands.clear()
        self.controller.g1_joint_state.transport.publish(js)
        self.controller.g1_imu.transport.publish(imu)

    def step(self, drive: Velocity | None) -> MotorCommandArray:
        self.observe(drive)
        (cmd,) = self.commands
        motor = JointTargets(
            "scene/main",
            self.names,
            position=tuple(cmd.q),
            velocity=tuple(cmd.dq),
            effort=tuple(cmd.tau),
            kp=tuple(cmd.kp),
            kd=tuple(cmd.kd),
        )
        self.backend.advance(round(DT / self.backend.timestep), [motor])
        return cmd


def keyboard(pressed: Callable[[int], bool]) -> Velocity:
    return (
        0.35 * pressed(glfw.KEY_W) - 0.28 * pressed(glfw.KEY_S),
        0.24 * (pressed(glfw.KEY_A) - pressed(glfw.KEY_D)),
        0.4 * (pressed(glfw.KEY_Q) - pressed(glfw.KEY_E)),
    )


def interactive(trial: Trial, stack: ExitStack) -> None:
    if not glfw.init():
        raise RuntimeError("GLFW could not start a window")
    stack.callback(glfw.terminate)
    window = glfw.create_window(
        1280, 800, "DimOS · Anchor 1 · WASD move · Q/E turn · Esc stop", None, None
    )
    if not window:
        raise RuntimeError("Could not create the MuJoCo window")
    stack.callback(glfw.destroy_window, window)
    glfw.make_context_current(window)
    light = trial.model.vis.headlight
    light.active = 1
    light.ambient[:] = [0.55, 0.55, 0.60]
    light.diffuse[:] = [0.78, 0.80, 0.82]
    ctx = mj.MjrContext(trial.model, mj.mjtFontScale.mjFONTSCALE_150)
    stack.callback(ctx.free)
    scene = mj.MjvScene(trial.model, maxgeom=4000)
    opt, cam = mj.MjvOption(), mj.MjvCamera()
    cam.distance, cam.azimuth, cam.elevation = 2.45, 122, -28

    def held(key: int) -> bool:
        return bool(glfw.get_key(window, key) == glfw.PRESS)

    while not glfw.window_should_close(window):
        start = time.perf_counter_ns()
        glfw.poll_events()
        if held(glfw.KEY_ESCAPE):
            break
        trial.step(keyboard(held))
        cam.lookat[:] = trial.pelvis.xpos
        mj.mjv_updateScene(trial.model, trial.data, opt, None, cam, mj.mjtCatBit.mjCAT_ALL, scene)
        mj.mjr_render(mj.MjrRect(0, 0, *glfw.get_framebuffer_size(window)), scene, ctx)
        glfw.swap_buffers(window)
        time.sleep(max(0.0, DT - (time.perf_counter_ns() - start) * 1e-9))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--runtime", type=Path, required=True)
    parser.add_argument("--interactive", action="store_true")
    parser.add_argument(
        "--velocity", nargs=3, type=float, default=(0.35, 0.0, 0.0), metavar=("VX", "VY", "WZ")
    )
    args = parser.parse_args()
    with ExitStack() as stack:
        trial = Trial(stack, coordinator(args.runtime))
        for action in ("arm", "activate"):
            if not trial.controller.task_invoke("anchor", action, {}):
                raise RuntimeError(trial.task.status())
        for _ in range(round(2 / DT)):
            trial.step(None)
        if args.interactive:
            interactive(trial, stack)
        else:
            origin = trial.pelvis.xpos.copy()
            for _ in range(round(4 / DT)):
                trial.step(tuple(args.velocity))
            print("4 s displacement (m)", np.round(trial.pelvis.xpos - origin, 4))
            for _ in range(round(3 / DT)):
                trial.step((0.0, 0.0, 0.0))
            print("settled pelvis (m)", np.round(trial.pelvis.xpos, 4), trial.task.status())
        trial.controller.set_estop(True)
        trial.observe(None)
        assert not trial.commands


if __name__ == "__main__":
    main()
