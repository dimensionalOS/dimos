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

"""The controller twin steps the real controller's runner: its observation and action mapping are the real controller's for the same readings (the time passed in, no clock, no sleeps)."""

from __future__ import annotations

import json
import math

import numpy as np
import pytest

from dimos.m20_sim2.battery import SimBatteryConfig
from dimos.m20_sim2.modules import controller
from dimos.m20_sim2.modules.controller import JOINT_NAMES, M20ControllerSim
from dimos.msgs.geometry_msgs.Quaternion import Quaternion
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.simulation.m20_policy_sim import config as real, runner as runner_module

NOW = 1_700_000_000_000_000_000
# The test world's charger (x, y).
CHARGER = (5.0, 0.0)
# The wheels' (robot order) and the legs' indices as basic_stair's network orders them: hipx x4, hipy x4, knee x4.
WHEELS = [3, 7, 11, 15]
LEGS_BY_TYPE = [0, 4, 8, 12, 1, 5, 9, 13, 2, 6, 10, 14]
# m20_controller.toml's basic_stair (the 0x3003 runner) as decoded from rl_deploy, written out by hand
STAIR_DEFAULT = np.array(
    [-0.1, -0.8, 1.6, 0.0, 0.1, -0.8, 1.6, 0.0, -0.1, 0.8, -1.6, 0.0, 0.1, 0.8, -1.6, 0.0]
)
STAIR_KP = [80.0, 80.0, 80.0, 0.0] * 4
STAIR_KD = [3.0, 3.0, 3.0, 0.6] * 4


class FakeSession:
    """onnxruntime's session for one frames runner: it keeps each input and answers ``action``."""

    def __init__(self, path: str, providers: list[str]) -> None:
        self.inputs: list[np.ndarray] = []
        self.action = np.zeros(16, np.float32)

    def get_inputs(self) -> list[object]:
        return [type("Input", (), {"name": "obs"})()]

    def run(self, _names: object, feed: dict[str, np.ndarray]) -> list[np.ndarray]:
        self.inputs.append(feed["obs"][0].copy())
        return [self.action[None]]


@pytest.fixture
def twin(tmp_path, monkeypatch):
    monkeypatch.setattr(runner_module.ort, "InferenceSession", FakeSession)
    (tmp_path / "policy_m20_5.onnx").write_bytes(b"")
    module = M20ControllerSim(policy_dir=tmp_path, battery=SimBatteryConfig(charger_xy=CHARGER))
    module._policy = module._runner()
    module._world_names = tuple(f"robot_open/{name}" for name in JOINT_NAMES)
    # The ids a world would give those joints, as its readings name them.
    module._world_ids = tuple(range(1, len(JOINT_NAMES) + 1))
    yield module
    module.dispose()


def session(twin: M20ControllerSim) -> FakeSession:
    return twin._policy.session


def readings(
    twin: M20ControllerSim,
    stamp_ns: int,
    position: np.ndarray = STAIR_DEFAULT,
    velocity: np.ndarray | None = None,
    orientation: Quaternion | None = None,
    gyro: Vector3 | None = None,
) -> None:
    ts = stamp_ns / 1e9
    twin._joints = JointState(
        ts=ts,
        name=list(JOINT_NAMES),
        position=list(position),
        velocity=list(np.zeros(16) if velocity is None else velocity),
    )
    twin._imu = Imu(
        orientation=orientation or Quaternion(0, 0, 0, 1),
        angular_velocity=gyro or Vector3(0, 0, 0),
        ts=ts,
    )


def rows(action) -> dict[str, list[float]]:
    fields = ("position", "velocity", "kp", "kd", "effort")
    return {field: [getattr(row, field) for row in action.joint_commands] for field in fields}


def drive(twin: M20ControllerSim, monkeypatch, vx: float, wz: float = 0.0) -> None:
    # the command is followed from the controller's wall clock, held here at NOW
    monkeypatch.setattr(controller.time, "time", lambda: NOW / 1e9)
    twin.move(Twist(linear=Vector3(vx, 0.0, 0.0), angular=Vector3(0.0, 0.0, wz)))


def test_it_drives_on_the_real_controller_s_navigation_gait_and_policy(twin):
    # standup()'s navigation_terrain "stairs" is gait 0x3003, basic_stair's, policy_m20_5.onnx at 50 Hz
    assert twin.config.gait == 0x3003
    assert twin._runner_name == "basic_stair"
    assert twin._policy.spec["policy"] == "policy_m20_5.onnx"
    assert twin.config.rate_hz == 50.0
    assert twin._policy.policy_dt == pytest.approx(0.02)


def test_the_observation_is_the_real_controller_s_frame(twin, monkeypatch):
    rng = np.random.default_rng(3)
    q = STAIR_DEFAULT + rng.normal(0, 0.1, 16)
    dq = rng.normal(0, 2.0, 16)
    # 0.1 rad of roll: the body's z axis leans toward -y
    roll = 0.1
    drive(twin, monkeypatch, 0.6)
    readings(
        twin,
        NOW,
        q,
        dq,
        Quaternion(math.sin(roll / 2), 0, 0, math.cos(roll / 2)),
        Vector3(0.3, -0.2, 0.1),
    )
    twin.act(NOW)
    (obs,) = session(twin).inputs
    frame = obs[:53]
    # rl_deploy's basic_stair frame: gyro x 0.25, gravity, command (wz x 0.25), legs' angles off default and speeds x 0.05, wheel speeds x 0.05, last action
    gravity = [0.0, -math.sin(roll), -math.cos(roll)]
    # 0.6 m/s on 0x3003 is axis 0.3 (/REAL_STEER over 2), slewed by 0.04 a step, x command_max 2: 0.08 m/s first
    command = [0.08, 0.0, 0.0]
    expected = np.concatenate(
        [
            np.array([0.3, -0.2, 0.1]) * 0.25,
            gravity,
            command,
            q[LEGS_BY_TYPE] - STAIR_DEFAULT[LEGS_BY_TYPE],
            dq[LEGS_BY_TYPE] * 0.05,
            dq[WHEELS] * 0.05,
            np.zeros(16),
        ]
    )
    np.testing.assert_allclose(frame, expected, atol=1e-6)
    # then 5 frames of history, oldest first: a fresh runner's are zero but the newest
    history = obs[53:].reshape(5, 53)
    assert not history[:4].any()
    np.testing.assert_array_equal(history[4], frame)


def test_the_command_ramps_as_the_real_controller_s(twin, monkeypatch):
    drive(twin, monkeypatch, 0.6)
    for k in range(12):
        readings(twin, NOW + k)
        twin.act(NOW + k)
    # the frame's command block follows gyro and gravity
    vx = [float(obs[6]) for obs in session(twin).inputs]
    # 0.04 of the axis a step toward 0.3, x 2 m/s: 0.08, 0.16, ... 0.6 after 8 steps, then held
    np.testing.assert_allclose(vx, [min(0.08 * (k + 1), 0.6) for k in range(12)], atol=1e-6)


def test_the_action_maps_to_the_real_controller_s_motor_targets(twin):
    action = np.linspace(-0.4, 0.4, 16).astype(np.float32)
    session(twin).action = action
    readings(twin, NOW)
    targets = rows(twin.act(NOW))
    position, velocity = np.array(targets["position"]), np.array(targets["velocity"])
    # legs_by_type_then_wheels, offset: the first 12 are hipx x4, hipy x4, knee x4 off the default x 0.25
    np.testing.assert_allclose(
        position[LEGS_BY_TYPE], STAIR_DEFAULT[LEGS_BY_TYPE] + 0.25 * action[:12], atol=1e-6
    )
    # the last 4 the wheels' (fl, fr, hl, hr) speeds x 10, their mean cancelled at a zero command (zero_command)
    wheels = 10 * action[12:].astype(np.float64)
    np.testing.assert_allclose(velocity[WHEELS], wheels - wheels.mean(), atol=1e-5)
    assert not velocity[LEGS_BY_TYPE].any()
    # rl_control's gains: basic_stair's on the legs, kp 0 on the wheels but zero_command's hold
    assert targets["kd"] == STAIR_KD
    kp = np.array(targets["kp"])
    np.testing.assert_array_equal(kp[LEGS_BY_TYPE], np.array(STAIR_KP)[LEGS_BY_TYPE])
    assert (kp[WHEELS] == twin.config.zero_command["hold_kp"]).all()


def test_driving_the_wheels_are_velocity_only(twin, monkeypatch):
    session(twin).action = np.full(16, 0.1, np.float32)
    drive(twin, monkeypatch, 0.6)
    readings(twin, NOW)
    targets = rows(twin.act(NOW))
    np.testing.assert_allclose(np.array(targets["velocity"])[WHEELS], 1.0, atol=1e-6)
    assert not np.array(targets["kp"])[WHEELS].any()


def test_a_cmd_vel_is_normalized_as_the_real_controller_s_handler_vel():
    # config.rs's RealSteer tests (basic_server.rs a_twist_is_normalized_by_the_commanded_gait_on_receipt)
    cfg = real.load_config(rl_deploy=False)
    cases = [
        (0x1001, [1.0, 0.4, 0.75], [0.5, 0.5, 0.5]),
        (0x3001, [0.25, 0.15, 0.25], [0.5, 0.5, 0.5]),
        (0x3002, [1.0, 0.5, 0.75], [0.5, 0.5, 0.5]),
        (0xF001, [1.0, 0.2, 0.3], [0.5, 0.5, 0.5]),
        (0x3003, [0.1, 0.05, 0.0], [0.1, 0.1, 0.0]),
        (0x3003, [0.09, 0.0, 0.0], [0.045, 0.0, 0.0]),
        (0x3003, [0.3, 0.0, 0.0], [0.15, 0.0, 0.0]),
        (0x1002, [0.15, 0.0, 0.0], [0.1, 0.0, 0.0]),
    ]
    for gait, velocity, axes in cases:
        np.testing.assert_allclose(real.real_steer_axes(cfg, gait, velocity), axes, atol=1e-6)


def test_the_robot_config_limits_every_runner_s_command_as_config_load_does():
    robot, vendor = real.load_config(rl_deploy=False), real.load_config()
    limit = robot["safety"]["command_limit"]
    assert robot["runners"]["basic_stair"]["command_limit"] == limit
    # basic_flat keeps its own
    assert robot["runners"]["basic_flat"]["command_limit"] == [2.0, 0.8, 1.0]
    assert all("command_limit" not in r for r in vendor["runners"].values())


def test_stale_readings_hold_the_legs_and_stop_the_wheels(twin):
    readings(twin, NOW - 10_000_000)
    stepped = rows(twin.act(NOW))
    late = NOW + round(2 * twin.config.reading_timeout_s * 1e9)
    held = rows(twin.act(late))
    assert len(session(twin).inputs) == 1
    assert np.array(held["position"])[LEGS_BY_TYPE].tolist() == (
        np.array(stepped["position"])[LEGS_BY_TYPE].tolist()
    )
    assert held["velocity"] == [0.0] * 16
    assert twin.holds == 1


def test_no_step_before_any_reading(twin):
    assert twin.act(NOW) is None


def test_fresh_readings_step_onto_the_world_joints(twin):
    readings(twin, NOW - 10_000_000)
    action = twin.act(NOW)
    assert [row.joint_id for row in action.joint_commands] == list(twin._world_ids)
    # applied from the readings' stamp, valid for its TTL past now
    assert abs(action.apply_at_ns - (NOW - 10_000_000)) < 1_000
    assert action.apply_at_ns + action.duration_ns == NOW + round(twin.config.command_ttl_s * 1e9)


def test_a_cmd_vel_is_clamped_and_a_non_finite_one_is_zero(twin, monkeypatch):
    drive(twin, monkeypatch, 9.0, 0.5)
    assert twin._command.tolist() == [twin.config.cmd_vel_limits[0], 0.0, 0.5]
    drive(twin, monkeypatch, math.nan)
    assert twin._command.tolist() == [0.0, 0.0, 0.0]


def test_on_a_world_with_its_own_clock_commands_are_scheduled_on_that_clock(twin):
    # the world started at 0 on its own clock and is 5 s in, while the readings and now are wall time
    world_now = 5_000_000_000
    twin._world_offset_ns = world_now - NOW
    readings(twin, NOW - 10_000_000)
    action = twin.act(NOW)
    assert abs(action.apply_at_ns - (world_now - 10_000_000)) < 1_000
    assert action.apply_at_ns + action.duration_ns == world_now + round(
        twin.config.command_ttl_s * 1e9
    )
    assert action.header.time_ns == world_now


def test_docked_it_drops_cmd_vel_as_the_real_controller_does(twin, monkeypatch):
    twin._where = CHARGER
    twin.dock()
    drive(twin, monkeypatch, 0.6)
    assert not twin._command.any()
    twin.undock()
    drive(twin, monkeypatch, 0.6)
    assert twin._command[0] == pytest.approx(0.6)


def test_lying_it_stops_and_drops_cmd_vel_until_it_stands(twin, monkeypatch):
    drive(twin, monkeypatch, 0.6)
    assert twin.liedown()
    assert not twin._command.any()
    drive(twin, monkeypatch, 0.6)
    assert not twin._command.any()
    assert twin.status()["lying"]
    assert twin.standup()
    drive(twin, monkeypatch, 0.6)
    assert twin._command[0] == pytest.approx(0.6)


def test_undocking_after_resting_on_the_charger_walks_again(twin, monkeypatch):
    # a depleted robot lies down on the charger, charges, then undocks: undock() stands it, as the real one's does
    twin._where = CHARGER
    assert twin.liedown()
    twin.dock()
    twin.undock()
    drive(twin, monkeypatch, 0.6)
    assert twin._command[0] == pytest.approx(0.6)


@pytest.mark.skipif(
    not (real.policy_dir() / "golden.json").is_file()
    or not (real.policy_dir() / "policy_m20_5.onnx").is_file(),
    reason="needs the vendor policies and golden.json (python -m dimos.simulation.m20_policy_sim.golden)",
)
def test_the_twin_s_steps_are_the_rust_controller_s_golden_steps(monkeypatch):
    """golden.json's basic_stair steps (the Rust controller's tests/golden.rs checks its runner against them) through the twin."""
    steps = json.loads((real.policy_dir() / "golden.json").read_text())["basic_stair"]
    twin = M20ControllerSim()
    try:
        twin._policy = twin._runner()
        twin._world_names = tuple(f"robot_open/{name}" for name in JOINT_NAMES)
        twin._world_ids = tuple(range(1, len(JOINT_NAMES) + 1))
        # golden.json gives axes: the twin's cmd_vel normalization is tested above
        axes = iter(np.array(step["axes"]) for step in steps)
        monkeypatch.setattr(real, "real_steer_axes", lambda cfg, gait, v: next(axes))
        monkeypatch.setattr(controller.time, "time", lambda: NOW / 1e9)
        twin.move(Twist(linear=Vector3(0.5, 0, 0)))
        for k, step in enumerate(steps):
            w, x, y, z = step["quat"]
            twin._joints = JointState(
                ts=NOW / 1e9, name=list(JOINT_NAMES), position=step["q"], velocity=step["dq"]
            )
            twin._imu = Imu(
                orientation=Quaternion(x, y, z, w),
                angular_velocity=Vector3(*step["gyro"]),
                linear_acceleration=Vector3(*step["accel"]),
                ts=NOW / 1e9,
            )
            targets = rows(twin.act(NOW + k))
            np.testing.assert_allclose(twin._policy.last_frame, step["frame"], atol=1e-5)
            np.testing.assert_allclose(
                np.array(targets["position"])[LEGS_BY_TYPE],
                np.array(step["target_q"])[LEGS_BY_TYPE],
                atol=1e-5,
            )
            np.testing.assert_allclose(
                np.array(targets["velocity"])[WHEELS], step["wheel_velocity"], atol=1e-4
            )
    finally:
        twin.dispose()
