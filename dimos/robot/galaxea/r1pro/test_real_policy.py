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

"""No ROS processes, hardware, or live transport are opened by these tests."""

from array import array
from dataclasses import dataclass
import json
import os
from pathlib import Path
import queue
import sys
import time
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from dimos.control.connection_source import ConnectionSource
from dimos.control.contract.limits import Limits, limits
from dimos.control.task import CoordinatorState, JointStateSnapshot
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.msgs.geometry_msgs.PoseArray import PoseArray
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.nav_msgs.Odometry import Odometry
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.std_msgs.Header import Header
from dimos.robot.galaxea.r1pro import policy_task
from dimos.robot.galaxea.r1pro.blueprints.basic.r1pro_policy import R1ProRealPolicyCoordinator
from dimos.robot.galaxea.r1pro.connection import (
    R1PRO_GRIPPER_JOINTS,
    R1PRO_UPPER_BODY_JOINTS,
    R1ProConnection,
    R1ProConnectionConfig,
)
from dimos.robot.galaxea.r1pro.mujoco_plant import R1ProPlant, pose
from dimos.robot.galaxea.r1pro.policy_task import POLICY_COMMAND_KEYS, TASK_TYPE, R1ProPolicyTask
from dimos.robot.galaxea.r1pro.webxr_policy_input import R1ProPolicyWebXR
from dimos.robot.galaxea.r1pro.wrist_fk import wrist_fk
from dimos.robot.get_all_blueprints import load_blueprint

RUN54 = "r1pro_run54_fix_ema005_clr1e4_10000u.onnx"
ROOT = np.array([0.4, -0.9, 0.3]), Rotation.from_euler("xyz", [0.1, 0.03, 0.6]).as_matrix()
OMEGA = [0.17, -0.12, 0.05]


def test_wrist_fk_parity_and_timing():
    bundle = os.getenv("R1PRO_SIM_BUNDLE")
    if not bundle:
        pytest.skip("Set R1PRO_SIM_BUNDLE to the pinned run45 asset bundle")
    pytest.importorskip("mujoco")
    plant = R1ProPlant(bundle)
    rng = np.random.default_rng(7045)
    low, high = plant.model.jnt_range[1:19].T
    errors = []
    for q in rng.uniform(low, high, size=(512, 18)):
        p, rot = rng.normal(size=3), Rotation.random(random_state=rng)
        plant.data.qpos[:3] = p
        plant.data.qpos[3:7] = rot.as_quat(scalar_first=True)
        plant.data.qpos[7:] = q
        plant.mj.mj_kinematics(plant.model, plant.data)
        for name, (actual_p, actual_r) in zip(
            ("left_wrist", "right_wrist"), wrist_fk(q, (p, rot.as_matrix())), strict=True
        ):
            reference = plant.data.site(name)
            errors.append(
                (
                    np.linalg.norm(actual_p - reference.xpos),
                    Rotation.from_matrix(actual_r.T @ reference.xmat.reshape(3, 3)).magnitude(),
                )
            )
    xyz, angle = np.max(errors, axis=0)
    print(f"FK maximum (512 SE(3) cases, both wrists): {xyz:.9g} m, {angle:.9g} rad")
    assert xyz < 1e-4 and angle < 1e-4
    t0 = time.perf_counter()
    for _ in range(5000):
        wrist_fk(q, ROOT)
    us = (time.perf_counter() - t0) * 200.0
    print(f"FK mean: {us:.2f} µs")


@dataclass
class Clock:
    wall: float = 10_000.0
    mono: float = 100.0

    def advance(self, dt=0.02):
        self.wall += dt
        self.mono += dt

    def state(self):
        return CoordinatorState(JointStateSnapshot(), t_now=self.mono, dt=0.02)


@pytest.fixture
def clock(monkeypatch):
    clock = Clock()
    monkeypatch.setattr(
        policy_task,
        "time",
        SimpleNamespace(time=lambda: clock.wall, perf_counter=lambda: clock.mono),
    )
    return clock


class ABISession:
    def __init__(self, *args, **kwargs):
        assert kwargs["providers"] == ["CPUExecutionProvider"]
        self.feeds = []
        self.raw = np.arange(21, dtype=np.float32)[None, :] * 0.03
        self.command = np.full((1, 21), 0.125, dtype=np.float32)

    def get_inputs(self):
        return [self._meta("state_history", ["N", 10, 60]), self._meta("urr_goal", ["N", 60])]

    def get_outputs(self):
        return [self._meta(name, ["N", 21]) for name in ("raw_action", "command")]

    @staticmethod
    def _meta(name, shape):
        return SimpleNamespace(name=name, shape=shape, type="tensor(float)")

    def run(self, names, feeds):
        assert names == ["raw_action", "command"]
        self.feeds.append({name: value.copy() for name, value in feeds.items()})
        return self.raw.copy(), self.command.copy()


@pytest.fixture
def task(clock, monkeypatch, tmp_path):
    monkeypatch.setitem(
        sys.modules,
        "onnxruntime",
        SimpleNamespace(
            SessionOptions=SimpleNamespace,
            InferenceSession=ABISession,
        ),
    )
    path = tmp_path / "not-read.onnx"
    path.touch()
    bounds = dict.fromkeys(POLICY_COMMAND_KEYS, Limits(-3, 3))
    return R1ProPolicyTask(TASK_TYPE, str(path), hardware_limits=bounds)


def feed(task, clock, q=None, dq=None, *, missing=None, age=None, imu_frame="imu_chassis_link"):
    q = np.zeros(18) if q is None else q
    dq = np.linspace(-0.09, 0.08, 18) if dq is None else dq
    for name, msg in {
        "joints": JointState(
            name=R1PRO_UPPER_BODY_JOINTS,
            position=q.tolist(),
            velocity=dq.tolist(),
            frame_id="base_link",
            ts=clock.wall - 0.01,
        ),
        "odometry": Odometry(
            pose=pose(*ROOT),
            twist=Twist(angular=Vector3(0, 0, 1.2)),
            frame_id="odom",
            child_frame_id="base_link",
            ts=clock.wall - 0.02,
        ),
        "imu": Imu(frame_id=imu_frame, angular_velocity=Vector3(*OMEGA), ts=clock.wall - 0.03),
    }.items():
        if missing == name:
            continue
        if age is not None and age[0] == name:
            msg.ts = clock.wall - age[1]
        getattr(task, f"on_{name}")(msg, clock.mono)
    return q, dq


def targets(clock, frame="odom", poses=None):
    if poses is None:
        poses = [pose(*w) for w in wrist_fk(np.zeros(18), ROOT)]
    return PoseArray(Header(clock.wall, frame), poses)


def exact_goal(wrists):
    p, r = ROOT
    result = np.zeros((1, 60), dtype=np.float32)
    for offset, (wp, wr) in zip((10, 20), wrists, strict=True):
        rotation = r.T @ wr
        result[0, offset : offset + 10] = [*(r.T @ (wp - p)), *rotation[:, 0], *rotation[:, 1], 1]
    return result


def test_hardware_abi_and_raw_forwarding(task, clock):
    q = np.linspace(0.1, 0.3, 18)
    _, dq = feed(task, clock, q)
    assert task.compute(clock.state()) is None  # fresh readings do not engage
    controllers = targets(clock, "webxr")
    task.on_controllers(targets(clock, "webxr_released", []), clock.mono)
    clock.advance()
    task.on_controllers(PoseArray(Header(clock.wall, "webxr"), controllers.poses), clock.mono)
    output = task.compute(clock.state())
    assert output is not None
    session = task.actor.session
    first = session.feeds[-1]
    row = np.array([*q, *dq, *OMEGA, *np.zeros(21)], dtype=np.float32)
    np.testing.assert_array_equal(first["state_history"], np.tile(row, (1, 10, 1)))
    np.testing.assert_array_equal(first["urr_goal"], exact_goal(wrist_fk(q, ROOT)))
    assert output[0].positions == session.command[0, 3:].tolist()
    assert output[1].velocities == session.command[0, :3].tolist()
    assert (
        task.compute(clock.state()) is None
    )  # no duplicate history/command on republished sensor data
    clock.advance()
    q, dq = feed(task, clock, q + 0.01)
    shifted = [
        pose((w.position.x + 0.01, w.position.y, w.position.z), ROOT[1]) for w in controllers.poses
    ]
    task.on_world_target(targets(clock, poses=shifted), clock.mono)
    assert task.compute(clock.state()) is not None
    # Mode change resets history; the next same-session tick uses previous raw output.
    clock.advance()
    q, dq = feed(task, clock, q + 0.01)
    assert task.compute(clock.state()) is not None
    next_row = np.asarray([*q, *dq, *OMEGA, *session.raw[0]], dtype=np.float32)
    np.testing.assert_array_equal(session.feeds[-1]["state_history"][0, -1], next_row)
    np.testing.assert_array_equal(
        session.feeds[-1]["state_history"][0, :-1], session.feeds[-2]["state_history"][0, 1:]
    )


@pytest.mark.parametrize("sensor", ["joints", "odometry", "imu"])
def test_missing_then_stale_feedback_clears_intent(task, clock, sensor):
    feed(task, clock, missing=sensor)
    task.on_world_target(targets(clock), clock.mono)
    assert task.compute(clock.state()) is None
    assert not task.is_active()
    clock.advance()
    feed(task, clock)
    task.on_world_target(targets(clock), clock.mono)
    assert task.compute(clock.state()) is not None
    clock.advance(0.13)
    feed(task, clock, missing=sensor)  # repeated or missing source cannot be rescued by others
    task.on_world_target(targets(clock), clock.mono)
    clock.advance(0.02)
    assert task.compute(clock.state()) is None
    assert not task.is_active()
    clock.advance()
    feed(task, clock)
    assert task.compute(clock.state()) is None  # recovery needs new intent


def test_reject_feedback_skew_and_wrong_gyro_frame(task, clock):
    feed(task, clock, age=("imu", 0.12))
    task.on_world_target(targets(clock), clock.mono)
    assert not task.is_active()
    clock.advance()
    feed(task, clock, imu_frame="imu_torso_link")
    task.on_world_target(targets(clock), clock.mono)
    assert task.compute(clock.state()) is None
    assert not task.is_active()


@pytest.mark.parametrize("index,value", [(0, np.inf), (4, np.nan), (1, 100.0), (5, 0.8)])
def test_reject_nonfinite_or_runaway_without_clamping(task, clock, index, value):
    feed(task, clock)
    task.on_world_target(targets(clock), clock.mono)
    task.actor.session.command[0, index] = value
    assert task.compute(clock.state()) is None
    assert not task.is_active() and not task.actor.initialized
    assert not np.any(task.actor.raw)
    assert not task.admit_write(dict.fromkeys(POLICY_COMMAND_KEYS, 0.125))


def test_estop_fences_pending_write_and_requires_post_clear_input(task, clock):
    feed(task, clock)
    task.on_world_target(targets(clock), clock.mono)
    assert task.compute(clock.state()) is not None
    values = dict.fromkeys(POLICY_COMMAND_KEYS, 0.125)
    task.set_estop(True)
    clock.advance()
    buffered = targets(clock)
    task.on_world_target(buffered, clock.mono)
    assert not task.admit_write(values)
    assert task.compute(clock.state()) is None and not task.is_active()
    clock.advance()
    task.set_estop(False)
    task.on_world_target(buffered, clock.mono)
    assert not task.is_active() and not np.any(task.actor.raw)
    clock.advance()
    feed(task, clock)
    task.on_controllers(targets(clock, "webxr"), clock.mono)
    assert not task.is_active()  # held grips do not rearm
    task.on_world_target(targets(clock), clock.mono)
    assert task.compute(clock.state()) is not None
    assert task.admit_write(values)
    assert not task.admit_write(values)  # consumed, not an idle hold


def test_post_inference_deadline(task, clock):
    feed(task, clock, age=("imu", 0.149))
    assert task.compute(clock.state()) is None  # excessive skew
    clock.advance()
    feed(task, clock)
    task.on_world_target(targets(clock), clock.mono)
    session = task.actor.session
    original = session.run

    def late(*args):
        clock.advance(0.021)
        return original(*args)

    session.run = late
    assert task.compute(clock.state()) is None
    assert not task.is_active()


@pytest.mark.parametrize("posture_scale, accepted", [(0.9, True), (1.0, False)])
def test_real_checkpoint(clock, posture_scale, accepted):
    bundle = os.getenv("R1PRO_SIM_BUNDLE")
    model = Path(bundle or ".") / "models" / RUN54
    if not model.is_file():
        pytest.skip("Run54 artifact absent; test_hardware_abi_and_raw_forwarding covers mock ABI")
    pytest.importorskip("onnxruntime")
    q = posture_scale * np.array(
        json.loads((model.parent.parent / "assets/BUNDLE.json").read_text())["home"]
    )
    lo_hi = limits(
        R1ProConnectionConfig(position_command_margins=dict.fromkeys(R1PRO_UPPER_BODY_JOINTS, 0.5))
    )
    task = R1ProPolicyTask(TASK_TYPE, str(model), hardware_limits=lo_hi)
    _, dq = feed(task, clock, q)
    task.on_controllers(targets(clock, "webxr_released", []), clock.mono)
    clock.advance()
    task.on_controllers(targets(clock, "webxr"), clock.mono)
    output = task.compute(clock.state())
    row = np.asarray([*q, *dq, *OMEGA, *np.zeros(21)], dtype=np.float32)
    expected_history = np.tile(row, (1, 10, 1))
    np.testing.assert_array_equal(task.actor.history, expected_history)
    raw, command = task.actor.session.run(
        None,
        dict(
            state_history=expected_history,
            urr_goal=exact_goal(wrist_fk(q, ROOT)),
        ),
    )
    assert (output is not None) is accepted
    if accepted:
        np.testing.assert_array_equal(task.actor.raw, raw[0])
        np.testing.assert_array_equal(output[1].velocities + output[0].positions, command[0])
    else:
        assert np.max(np.abs(command[0, 3:] - q)) > policy_task.MAX_POSITION_ERROR_RAD
        assert not task.is_active() and not np.any(task.actor.raw)


@pytest.fixture
def policy_connection():
    conn = R1ProConnection(policy_timeout_s=0.15)
    try:
        yield conn
    finally:
        conn.stop()


def test_ros_imu_worker_preserves_source_clock_and_covariance(policy_connection):
    conn = policy_connection
    stamp = time.time() - 0.01

    def imu_message(ts, x):
        return SimpleNamespace(
            header=SimpleNamespace(
                stamp=SimpleNamespace(sec=int(ts), nanosec=int((ts % 1) * 1e9)),
                frame_id="imu_chassis_link",
            ),
            angular_velocity=Vector3(x, -0.2, 0.3),
            linear_acceleration=Vector3(0, 0, 9.8),
            orientation=SimpleNamespace(x=0, y=0, z=0, w=1),
            orientation_covariance=array("d", [0] * 9),
            linear_acceleration_covariance=array("d", [0] * 9),
            angular_velocity_covariance=array("d", [-1] + [0] * 8),
        )

    ros_q = queue.Queue()
    for msg in (imu_message(stamp, 0.1), imu_message(stamp - 0.005, 9), imu_message(0, 9), None):
        ros_q.put(msg)
    conn._imu_loop("imu_chassis", ros_q)
    result = conn._latest_imu_chassis
    assert result is not None
    assert abs(result.ts - stamp) < 1e-6
    assert result.frame_id == "imu_chassis_link"
    assert result.angular_velocity.x == 0.1
    assert result.angular_velocity_covariance[0] == -1.0


def test_ros_incomplete_segment_cannot_renew_its_stamp(policy_connection):
    conn = policy_connection
    wall = time.time() - 0.01
    msg = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=int(wall), nanosec=int((wall % 1) * 1e9))),
        position=[0.2] * 4,
        velocity=[0.1] * 4,
        effort=[],
    )
    conn._on_feedback_torso(msg, None)
    assert conn._latest_torso_dq == [0.1] * 4
    stamp = conn._ts_torso
    assert abs(stamp - wall) < 1e-6
    msg.header.stamp.nanosec += 1_000_000
    msg.velocity = []
    conn._on_feedback_torso(msg, None)
    assert conn._ts_torso == stamp


def test_blueprint_registry_and_parser(monkeypatch, request):
    def no_hardware(*args, **kwargs):
        pytest.fail("Blueprint parsing must not touch hardware")

    monkeypatch.setattr(R1ProConnection, "build", no_hardware)
    monkeypatch.setattr(R1ProConnection, "connect", no_hardware)
    monkeypatch.delenv("R1PRO_POLICY_ONNX", raising=False)
    blueprint = load_blueprint("r1pro-policy").solidify()
    parser = BlueprintConfigParser(blueprint)
    parsed = parser.parse(environ={})
    names = {atom.module: atom.name for atom in blueprint.blueprints}
    assert set(names) == {R1ProConnection, R1ProRealPolicyCoordinator, R1ProPolicyWebXR}
    conn = parsed.module_kwargs(names[R1ProConnection])
    coord = parsed.module_kwargs(names[R1ProRealPolicyCoordinator])
    assert not conn["boot_vendor_stack"] and not conn["diagnostic_tap"]
    assert not coord["connections"][0]["send_idle_holds"] and coord["tick_rate"] == 50
    assert {t["name"] for t in coord["tasks"]} == {TASK_TYPE, "left_gripper", "right_gripper"}
    assert [t["joint_names"][0] for t in coord["tasks"][1:]] == R1PRO_GRIPPER_JOINTS
    assert (
        blueprint.remapping_map[(names[R1ProRealPolicyCoordinator], "r1pro_imu")] == "imu_chassis"
    )
    coordinator = R1ProRealPolicyCoordinator(**coord)
    request.addfinalizer(coordinator.stop)
    assert "wrist_targets" in coordinator.inputs
    with pytest.raises(ValueError, match="R1PRO_POLICY_ONNX"):
        coordinator.build()
    opt_in = parser.parse(["--r1proconnection.diagnostic-tap=true"], environ={})
    assert opt_in.module_kwargs(names[R1ProConnection])["diagnostic_tap"]


def test_real_publication_boundary(task, clock, monkeypatch, request):
    blueprint = load_blueprint("r1pro-policy").solidify()
    parsed = BlueprintConfigParser(blueprint).parse(environ={})
    coordinator = R1ProRealPolicyCoordinator(**parsed.module_kwargs("ControlCoordinator"))
    request.addfinalizer(coordinator.stop)
    (declaration,) = coordinator.config.connections
    source = ConnectionSource(
        declaration, ["position_command", "velocity_command"], ["joint_state", "imu"], 0.2
    )
    assert source.command({}) == {}
    coordinator._tasks[TASK_TYPE] = task
    published = []
    monkeypatch.setattr(
        R1ProRealPolicyCoordinator.__bases__[0],
        "_publish_command",
        lambda self, robot, values: published.append(values),
    )
    jaws = {f"{R1PRO_GRIPPER_JOINTS[0]}/position": 0.05}
    coordinator._publish_command("r1pro", jaws)
    assert published == []
    feed(task, clock)
    task.on_world_target(targets(clock), clock.mono)
    assert task.compute(clock.state()) is not None
    values = {**dict.fromkeys(POLICY_COMMAND_KEYS, 0.125), **jaws}
    coordinator._publish_command("r1pro", values)
    assert published == [values]
    coordinator._publish_command("r1pro", values)
    assert published == [values]
