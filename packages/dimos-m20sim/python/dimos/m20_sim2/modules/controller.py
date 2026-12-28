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

"""The M20 controller's sim twin: the M20's body in a sim2 world, walked by its policy on ``cmd_vel``. As the real controller (``M20Controller``), it is the M20's hardware (its USD, served, and its links on tf), reads its 16 motors (``joint_state``) and the body IMU (``imu``), and runs the walking policy at 50 Hz on wall time, commanding the legs' positions and the wheels' velocities (``joint_command``). As the real one, it steps only on fresh, finite readings: a joint state or IMU sample older than the real controller's ``safety.imu_timeout_s`` holds the legs at their last targets and stops the wheels, so a world too slow to keep up fails as the robot would."""

from __future__ import annotations

from functools import cache
import math
from pathlib import Path
import sys
import threading
import time
from typing import Any

import numpy as np
from numpy.typing import NDArray
from pydantic import Field
from scipy.spatial.transform import Rotation

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT, DIMOS_PROJECT_ROOT
from dimos.core.core import rpc
from dimos.core.stream import In, Out
from dimos.m20_sim2.battery import SimBattery, SimBatteryConfig
from dimos.m20_sim2.modules.robot import M20Body, M20BodyConfig
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.control_msgs.ActionCommand import ActionCommand
from dimos.msgs.raw.control_msgs.JointCommand import JointCommand
from dimos.msgs.raw.std_msgs.Header import Header
from dimos.msgs.raw.std_msgs.Time import Time
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.sensor_msgs.BatteryState import BatteryState
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.deeprobotics.m20 import constants
from dimos.robot.deeprobotics.m20.controller.module import M20ControllerConfig
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.sensors.sampling import Acquisition
from dimos.sim2.state import BODY_WIDTH
from dimos.simulation.go2_legged.policy import Proprioception
from dimos.simulation.m20_sim.policy import LEG_JOINTS, M20Policy
from dimos.utils.logging_config import setup_logger

if sys.version_info >= (3, 11):
    import tomllib
else:
    import tomli as tomllib


logger = setup_logger()

# The real controller's TOML (its policy limits, IMU timeout and zero-command wheel hold), which the twin keeps too.
CONTROLLER_TOML = (
    DIMOS_PROJECT_ROOT / "packages/dimos-robots/crates/dimos-m20-controller/m20_controller.toml"
)


@cache
def real_controller() -> dict[str, Any]:
    return tomllib.loads(CONTROLLER_TOML.read_text())


def real_target_limits(joints: tuple[str, ...]) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
    """The real controller's clamp on each policy target (rl_deploy's limit_goal_pos_vel), hipx widened by policy_hipx_widen of its width at each end."""
    robot = real_controller()["robot"]
    widen = robot["policy_hipx_widen"]
    ranges = {}
    for name, low, high in zip(
        robot["joint_names"], robot["policy_limit_lower"], robot["policy_limit_upper"], strict=True
    ):
        if name.endswith("_hipx_joint"):
            low, high = low * (1 + widen) - high * widen, high * (1 + widen) - low * widen
        ranges[name] = (low, high)
    low_high = np.array([ranges[joint] for joint in joints])
    return low_high[:, 0], low_high[:, 1]


# zero_command's hold groups (config.rs WheelHold): which of the wheels (fl, fr, hl, hr) share a held mean position.
WHEEL_HOLD_GROUPS = {
    "wheels": ((0,), (1,), (2,), (3,)),
    "sides": ((0, 2), (1, 3)),
    "common": ((0, 1, 2, 3),),
}


class M20ControllerSimConfig(M20BodyConfig):
    # The policy (ONNX); None is the vendor's open sdk_deploy actor, fetched on start.
    policy_path: Path | None = None
    # The policy was trained stepping at 50 Hz.
    rate_hz: float = Field(default=50.0, gt=0)
    # How long a policy step's targets stay valid in the world, unless a newer step replaces them.
    command_ttl_s: float = Field(default=0.1, gt=0)
    # Seconds a cmd_vel is followed for (the real blueprint's command_timeout_s, the vendor bridge's).
    command_timeout_s: float = Field(default=constants.CMD_VEL_TIMEOUT_S, gt=0)
    # The real controller's cmd_vel clamp (m/s, m/s, rad/s).
    cmd_vel_limits: tuple[float, float, float] = M20ControllerConfig.model_fields[
        "cmd_vel_limits"
    ].default
    # A joint state or IMU sample older than this (s, from its stamp) is not stepped on: the real safety.imu_timeout_s.
    reading_timeout_s: float = Field(
        default_factory=lambda: float(real_controller()["safety"]["imu_timeout_s"]), gt=0
    )
    # The real controller's zero_command: at a zero command the wheels' common velocity is cancelled and their positions held.
    zero_command: dict[str, Any] = Field(
        default_factory=lambda: dict(real_controller()["states"]["rl_control"]["zero_command"])
    )
    # How often joint_state goes out (the motors' readings).
    joint_state_hz: float = Field(default=50.0, gt=0)
    # Its battery packs and the charger it docks on (no physical dock: it docks within the charger's radius).
    battery: SimBatteryConfig = Field(default_factory=SimBatteryConfig)
    # How often the packs report (the real controller's are about 1 Hz).
    battery_hz: float = Field(default=1.0, gt=0)


class M20ControllerSim(M20Body):
    """The M20 controller's twin: cmd_vel and imu in; joint_state, joint_command and the M20's tf out; its policy steps only on fresh, finite readings, else holds its legs."""

    _simulation: SimModule
    config: M20ControllerSimConfig
    cmd_vel: In[Twist]
    imu: In[Imu]
    joint_state: Out[JointState]
    joint_command: Out[JointState]
    # Both packs together and each pack, as the real controller reports them.
    battery: Out[BatteryState]
    battery_left: Out[BatteryState]
    battery_right: Out[BatteryState]
    # The motors' targets, to the world.
    actions: Out[ActionCommand]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._lock = threading.Lock()
        self._policy: M20Policy | None = None
        self._joints: JointState | None = None
        self._imu: Imu | None = None
        self._command = np.zeros(len(self.config.cmd_vel_limits))
        self._command_until = -math.inf
        self._names = M20Policy.joint_names
        self._limits = real_target_limits(self._names)
        # Each joint's mechanical range (the USD's limits): a leg target past it would only press on the stop, and the world refuses a target outside a joint's range, so the legs' targets are held inside it.
        joints = [
            {joint.name: joint for joint in self.config.usd.joints}[name] for name in self._names
        ]
        # a joint without a limit (the wheels) is unlimited
        self._joint_range = (
            np.array([-np.inf if joint.lower is None else joint.lower for joint in joints]),
            np.array([np.inf if joint.upper is None else joint.upper for joint in joints]),
        )
        self._kp = np.asarray(M20Policy.kp, dtype=np.float64)
        self._kd = np.asarray(M20Policy.kd, dtype=np.float64)
        self._world_names: tuple[str, ...] | None = None
        self._last_targets: (
            tuple[NDArray[np.float64], NDArray[np.float64], NDArray[np.float64]] | None
        ) = None
        self._based_on_ns = 0
        self._wheel_hold: NDArray[np.float64] | None = None
        self._holding = ""
        self._sequence: int | None = None
        self._clock_id: str | None = None
        self._joint_sampling = Acquisition(self.config.joint_state_hz)
        self._battery = SimBattery(self.config.battery)
        self._battery_sampling = Acquisition(self.config.battery_hz)
        # The body's last true position in the world (x, y) and its stamp, which the battery drains by.
        self._where: tuple[float, float] | None = None
        self._where_ns: int | None = None
        self._stopping = threading.Event()
        self._walker: threading.Thread | None = None
        self.steps = self.holds = self.ticks = 0

    @rpc
    def build(self) -> None:
        super().build()
        self._clock_id = self._simulation.simulation_config()["sim_clock_id"]
        path = self.config.policy_path
        self._policy = M20Policy(path) if path is not None else M20Policy.load()

    @rpc
    def start(self) -> None:
        super().start()
        self._walker = threading.Thread(target=self._walk, name="m20-policy", daemon=True)
        self._walker.start()

    @rpc
    def stop(self) -> None:
        self._stopping.set()
        if self._walker is not None:
            self._walker.join(timeout=DEFAULT_THREAD_JOIN_TIMEOUT)
        super().stop()

    async def handle_cmd_vel(self, twist: Twist) -> None:
        self.move(twist)

    @rpc
    def move(self, twist: Twist) -> None:
        """Follow ``twist`` (vx, vy, wz) for command_timeout_s, clamped as the real controller clamps it."""
        values = np.array([twist.linear.x, twist.linear.y, twist.angular.z])
        if not np.isfinite(values).all():
            raise ValueError("cmd_vel must be finite")
        limits = np.asarray(self.config.cmd_vel_limits)
        with self._lock:
            self._command = np.clip(values, -limits, limits)
            self._command_until = time.time() + self.config.command_timeout_s

    async def handle_imu(self, sample: Imu) -> None:
        with self._lock:
            self._imu = sample

    async def handle_observations(self, sample: WorldState) -> None:
        await super().handle_observations(sample)
        joints = self._read_joints(sample)
        if joints is None:
            return
        with self._lock:
            self._joints = joints
        if self._joint_sampling.due(sample.header):
            self.joint_state.publish(joints)
        self._update_battery(sample)

    def _update_battery(self, sample: WorldState) -> None:
        """Drain (or charge) the battery by what the body did since the last sample, and report it when due."""
        body = self.tf_frames[constants.BASE_FRAME]
        if body not in sample.body_ids:
            return
        start = sample.body_ids.index(body) * BODY_WIDTH
        x, y = sample.body_values[start : start + 2]
        with self._lock:
            if self._where is not None and self._where_ns is not None:
                walked = math.dist((x, y), self._where)
                dt = max(0, sample.header.time_ns - self._where_ns) / 1e9
                self._battery.update(walked, dt)
            self._where, self._where_ns = (x, y), sample.header.time_ns
            if not self._battery_sampling.due(sample.header):
                return
            state = BatteryState(
                ts=sample.header.time_ns / 1e9,
                frame_id=body,
                percentage=self._battery.percentage,
                power_supply_status=self._battery.power_supply_status,
            )
        for port in (self.battery, self.battery_left, self.battery_right):
            port.publish(state)

    @rpc
    def dock(self) -> None:
        """Dock on the charger: returns once charging, else raises RuntimeError (away from the charger)."""
        with self._lock:
            if self._where is None:
                raise RuntimeError("no position yet")
            self._battery.dock(self._where)
        logger.info("M20 controller sim: docked, charging", percentage=self._battery.percentage)

    @rpc
    def undock(self) -> None:
        """Leave the charger."""
        with self._lock:
            self._battery.docked = False
        logger.info("M20 controller sim: undocked", percentage=self._battery.percentage)

    @rpc
    def standup(self) -> bool:
        """The twin stands whenever its policy runs."""
        return True

    @rpc
    def liedown(self) -> bool:
        """The twin does not lie down; its policy keeps it standing."""
        return True

    @rpc
    def charge_status(self) -> dict[str, Any]:
        with self._lock:
            return {
                "charging": self._battery.docked,
                "percentage": self._battery.percentage,
                "at_charger": self._where is not None and self._battery.at_charger(self._where),
            }

    def _read_joints(self, sample: WorldState) -> JointState | None:
        """Its 16 motors' angles and speeds in the world, named as the real controller names them."""
        truth = sample.joint_truth
        if self._world_names is None:
            prefix = f"{self.namespace}/" if self.namespace else ""
            found = {
                name.rpartition("/")[2]: name for name in truth.name if name.startswith(prefix)
            }
            missing = [name for name in self._names if name not in found]
            if missing:
                raise ValueError(f"the world has no M20 joints {missing} under {prefix!r}")
            self._world_names = tuple(found[name] for name in self._names)
        index = {name: i for i, name in enumerate(truth.name)}
        rows = [index[name] for name in self._world_names]
        return JointState(
            ts=sample.header.time_ns / 1e9,
            name=list(self._names),
            position=np.asarray(truth.position)[rows].tolist(),
            velocity=np.asarray(truth.velocity)[rows].tolist(),
            effort=[],
        )

    def _walk(self) -> None:
        """One policy step per period of wall time; a late tick skips the ones it missed."""
        period = 1.0 / self.config.rate_hz
        due = time.monotonic()
        while not self._stopping.wait(max(0.0, due - time.monotonic())):
            try:
                action = self.act(time.time_ns())
            except Exception:
                # Thread boundary: a failed step stops walking, logged once.
                logger.exception("M20 controller sim: its policy step failed; it stops walking")
                return
            if action is not None:
                self.actions.publish(action)
            due += period
            late = time.monotonic() - due
            if late >= 0:
                due += math.ceil(late / period) * period

    def _readings(self, now: float) -> tuple[JointState, Imu] | str:
        joints, imu = self._joints, self._imu
        if self._policy is None or joints is None or imu is None:
            return "no joint state and IMU sample yet"
        age = now - min(joints.ts, imu.ts)
        if age > self.config.reading_timeout_s:
            return f"its readings are {age * 1e3:.0f} ms old"
        q, w = imu.orientation, imu.angular_velocity
        values = (*joints.position, *joints.velocity, q.x, q.y, q.z, q.w, w.x, w.y, w.z)
        if not np.isfinite(values).all():
            return "a reading is not finite"
        if math.hypot(q.x, q.y, q.z, q.w) == 0:
            return "the IMU's orientation is no rotation"
        return joints, imu

    def act(self, now_ns: int) -> ActionCommand | None:
        """One policy step at wall time ``now_ns``; its last leg targets (wheels stopped) while it cannot step; None before its first step."""
        with self._lock:
            self.ticks += 1
            now = now_ns / 1e9
            readings = self._readings(now)
            if isinstance(readings, str):
                self.holds += 1
                if not self._holding:
                    logger.warning("M20 controller sim: holding its legs", reason=readings)
                self._holding = readings
                if self._last_targets is None:
                    return None
                position, _, kp = self._last_targets
                held = (position, np.zeros_like(position), kp)
                self.joint_command.publish(self._joint_command(held, now))
                return self._command_action(held, now_ns)
            self._holding = ""
            joints, imu = readings
            command = self._command if now < self._command_until else np.zeros_like(self._command)
            targets = self._step(joints, imu, command)
            self._last_targets = targets
            self._based_on_ns = round(min(joints.ts, imu.ts) * 1e9)
            self.steps += 1
            self.joint_command.publish(self._joint_command(targets, now))
            return self._command_action(targets, now_ns)

    def _step(
        self, joints: JointState, imu: Imu, command: NDArray[np.float64]
    ) -> tuple[NDArray[np.float64], NDArray[np.float64], NDArray[np.float64]]:
        """The policy's (position, velocity, kp) targets: leg positions, wheel velocities (their positions free)."""
        assert self._policy is not None
        q, w = imu.orientation, imu.angular_velocity
        # The Yesense twin's samples are in the body's axes: its orientation is the body's.
        world_from_body = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        positions = np.asarray(joints.position, dtype=np.float64)
        velocities = np.asarray(joints.velocity, dtype=np.float64)
        observed = Proprioception(
            angular_velocity=np.array([w.x, w.y, w.z]),
            gravity=world_from_body.T @ np.array([0.0, 0.0, -1.0]),
            joint_position=positions,
            joint_velocity=velocities,
        )
        targets = np.clip(self._policy.act(observed, command), *self._limits)
        legs = np.arange(len(targets)) < LEG_JOINTS
        position = np.where(legs, np.clip(targets, *self._joint_range), positions)
        velocity = np.where(legs, 0.0, targets)
        kp = self._kp.copy()
        self._zero_command_wheels(command, positions, position, velocity, kp)
        return position, velocity, kp

    def _zero_command_wheels(
        self,
        command: NDArray[np.float64],
        q: NDArray[np.float64],
        position: NDArray[np.float64],
        velocity: NDArray[np.float64],
        kp: NDArray[np.float64],
    ) -> None:
        """The real controller's zero_command (state_machine.rs zero_command_wheels), in place: at a zero command the wheels' velocity targets lose their mean and the wheels are sprung back (hold_kp) to where they stopped."""
        zero = self.config.zero_command
        if command.any():
            self._wheel_hold = None
            return
        wheels = np.arange(LEG_JOINTS, len(velocity))
        if zero["cancel_wheel_drift"]:
            velocity[wheels] -= velocity[wheels].mean()
        if zero["hold_kp"] > 0.0:
            if self._wheel_hold is None:
                self._wheel_hold = q[wheels].copy()
            for group in map(list, WHEEL_HOLD_GROUPS[zero.get("hold", "wheels")]):
                error = (self._wheel_hold[group] - q[wheels[group]]).mean()
                kp[wheels[group]] = zero["hold_kp"]
                position[wheels[group]] = q[wheels[group]] + error

    def _joint_command(
        self,
        targets: tuple[NDArray[np.float64], NDArray[np.float64], NDArray[np.float64]],
        now: float,
    ) -> JointState:
        position, velocity, _ = targets
        return JointState(
            ts=now, name=list(self._names), position=position.tolist(), velocity=velocity.tolist()
        )

    def _command_action(
        self,
        targets: tuple[NDArray[np.float64], NDArray[np.float64], NDArray[np.float64]],
        now_ns: int,
    ) -> ActionCommand:
        """The targets as the world's motor action: applied now (their readings' stamp has passed), valid for command_ttl_s."""
        assert self._clock_id is not None and self._world_names is not None
        position, velocity, kp = targets
        period_ns = round(1e9 / self.config.rate_hz)
        tick = now_ns // period_ns
        self._sequence = tick if self._sequence is None else max(self._sequence + 1, tick)
        names = list(self._world_names)
        rows = (
            ("position", position),
            ("velocity", velocity),
            ("kp", kp),
            ("kd", self._kd),
            ("effort", np.zeros(len(names))),
        )
        return ActionCommand(
            header=SampleHeader(
                clock_id=self._clock_id,
                epoch=0,
                time_ns=now_ns,
                source_id=self.config.instance_name or "m20/controller",
                sequence=self._sequence,
            ),
            based_on_time_ns=self._based_on_ns,
            apply_at_ns=self._based_on_ns,
            valid_until_ns=max(now_ns, self._based_on_ns) + round(self.config.command_ttl_s * 1e9),
            joint_commands_length=len(rows),
            joint_commands=[
                JointCommand(
                    header=Header(stamp=Time(sec=now_ns // 10**9, nsec=now_ns % 10**9)),
                    joint_names_length=len(names),
                    joint_names=names,
                    interface_name=interface,
                    values_length=len(names),
                    values=[float(v) for v in values],
                )
                for interface, values in rows
            ],
        )

    @rpc
    def status(self) -> dict[str, Any]:
        with self._lock:
            return {
                "steps": self.steps,
                "holds": self.holds,
                "ticks": self.ticks,
                "holding": self._holding,
                "command": self._command.tolist(),
                "battery": self._battery.percentage,
                "docked": self._battery.docked,
            }
