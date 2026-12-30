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

"""The M20 controller's sim twin: the M20's body in a sim2 world, walked by its policy on ``cmd_vel``. As the real controller (``M20Controller``), it is the M20's hardware (its USD, served, and its links on tf), reads its 16 motors (``joint_state``) and the body IMU (``imu``), and runs the walking policy the real one drives on (its navigation gait's runner from m20_controller.toml, with the real controller's observation, command scaling, slew and history: ``m20_policy_sim``'s mirror of the Rust runner) at the TOML's 50 Hz on wall time, commanding the legs' positions and the wheels' velocities (``joint_command``). As the real one, it steps only on fresh, finite readings: a joint state or IMU sample older than the real controller's ``safety.imu_timeout_s`` holds the legs at their last targets and stops the wheels, so a world too slow to keep up fails as the robot would."""

from __future__ import annotations

import math
from pathlib import Path
import threading
import time
from typing import Any

import numpy as np
from numpy.typing import NDArray
from pydantic import Field

from dimos.constants import DEFAULT_THREAD_JOIN_TIMEOUT
from dimos.core.core import rpc
from dimos.core.stream import In, Out
from dimos.m20_sim2.battery import SimBattery, SimBatteryConfig
from dimos.m20_sim2.modules.robot import M20Body, M20BodyConfig
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.raw.common_msgs.SampleHeader import SampleHeader
from dimos.msgs.raw.world_msgs.ActionCommand import ActionCommand
from dimos.msgs.raw.world_msgs.JointCommand import JointCommand
from dimos.msgs.raw.world_msgs.WorldState import WorldState
from dimos.msgs.sensor_msgs.BatteryState import BatteryState
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.deeprobotics.m20 import constants
from dimos.robot.deeprobotics.m20.controller.module import NAVIGATION_GAITS, M20ControllerConfig
from dimos.sim2.modules.sim import SimModule
from dimos.sim2.sensors.sampling import Acquisition
from dimos.sim2.state import BODY_WIDTH, body_names, hashed_id, joint_names, joint_rows
from dimos.simulation.m20_policy_sim import config as real
from dimos.simulation.m20_policy_sim.runner import RobotState, Runner
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# The real controller's TOML (its runners, timing, IMU timeout and zero-command wheel hold) as the Rust controller loads it.
REAL = real.load_config(rl_deploy=False)
# The motors' order everywhere in the real controller: fl, fr, hl, hr x (hipx, hipy, knee, wheel).
JOINT_NAMES: tuple[str, ...] = tuple(REAL["robot"]["joint_names"])
# The policy's rate: control_hz ticks, one policy step every policy_decimation of them.
POLICY_HZ = REAL["timing"]["control_hz"] / REAL["timing"]["policy_decimation"]


# zero_command's hold groups (config.rs WheelHold): which of the wheels (fl, fr, hl, hr) share a held mean position.
WHEEL_HOLD_GROUPS = {
    "wheels": ((0,), (1,), (2,), (3,)),
    "sides": ((0, 2), (1, 3)),
    "common": ((0, 1, 2, 3),),
}


class M20ControllerSimConfig(M20BodyConfig):
    # The gait it drives on: the real controller's navigation gait (standup()'s navigation_terrain), whose runner and policy are the TOML's.
    gait: int = NAVIGATION_GAITS[M20ControllerConfig.model_fields["navigation_terrain"].default]
    # Where the vendor policies (ONNX) are; None is where the real controller looks (M20_POLICY_DIR, the robot's, else ~/.cache/dimos/m20_policies).
    policy_dir: Path | None = None
    # The real controller's policy rate.
    rate_hz: float = Field(default=POLICY_HZ, gt=0)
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
        default_factory=lambda: float(REAL["safety"]["imu_timeout_s"]), gt=0
    )
    # The real controller's zero_command: at a zero command the wheels' common velocity is cancelled and their positions held.
    zero_command: dict[str, Any] = Field(
        default_factory=lambda: dict(REAL["states"]["rl_control"]["zero_command"])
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
        self._policy: Runner | None = None
        self._joints: JointState | None = None
        self._imu: Imu | None = None
        self._command = np.zeros(len(self.config.cmd_vel_limits))
        self._command_until = -math.inf
        self._names = JOINT_NAMES
        self._wheels = real.IS_WHEEL
        self._runner_name = real.runner_for_gait(REAL, self.config.gait) or str(
            REAL["states"]["rl_control"]["fallback_runner"]
        )
        # Each joint's mechanical range (the USD's limits): a leg target past it would only press on the stop, and the world refuses a target outside a joint's range, so the legs' targets are held inside it.
        joints = [
            {joint.name: joint for joint in self.config.usd.joints}[name] for name in self._names
        ]
        # a joint without a limit (the wheels) is unlimited
        self._joint_range = (
            np.array([-np.inf if joint.lower is None else joint.lower for joint in joints]),
            np.array([np.inf if joint.upper is None else joint.upper for joint in joints]),
        )
        self._world_names: tuple[str, ...] | None = None
        self._world_ids: tuple[int, ...] | None = None
        # the last step's (position, velocity, kp, kd)
        self._last_targets: tuple[NDArray[np.float64], ...] | None = None
        self._based_on_ns = 0
        self._wheel_hold: NDArray[np.float64] | None = None
        self._holding = ""
        self._sequence: int | None = None
        self._clock_id: int | None = None
        self._joint_sampling = Acquisition(self.config.joint_state_hz)
        self._battery = SimBattery(self.config.battery)
        self._battery_sampling = Acquisition(self.config.battery_hz)
        # The body's last true position in the world (x, y) and its stamp, which the battery drains by.
        self._where: tuple[float, float] | None = None
        self._where_ns: int | None = None
        # The world's clock minus wall time at its last sample: commands are scheduled on the world's clock, which starts at 0 off wall time and drifts from it at a speed other than 1.
        self._world_offset_ns = 0
        # While lying (liedown() until standup()) it drops cmd_vel, as the real robot does not walk lying.
        self._lying = False
        self._stopping = threading.Event()
        self._walker: threading.Thread | None = None
        self.steps = self.holds = self.ticks = 0

    @rpc
    def build(self) -> None:
        super().build()
        self._clock_id = self._simulation.simulation_config()["sim_clock_id"]
        self._policy = self._runner()

    def _runner(self) -> Runner:
        """The gait's runner as the real controller builds it: its TOML section, its ONNX from the policy folder."""
        spec = REAL["runners"][self._runner_name]
        folder = self.config.policy_dir or real.policy_dir()
        if not (folder / spec["policy"]).is_file():
            raise FileNotFoundError(
                f"{folder / spec['policy']} is missing: the vendor policies are not committed (vendor IP); "
                "extract them from the robot's rl_deploy with "
                "`python -m dimos.simulation.m20_policy_sim.extract_policies rl_deploy ~/.cache/dimos/m20_policies`, "
                "or point M20_POLICY_DIR at them"
            )
        runner = Runner(self._runner_name, spec, REAL["robot"], folder)
        runner.policy_dt = 1.0 / self.config.rate_hz
        logger.info(
            "M20 controller sim: policy",
            gait=hex(self.config.gait),
            runner=self._runner_name,
            policy=spec["policy"],
        )
        return runner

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
        """Follow ``twist`` (vx, vy, wz) for command_timeout_s, clamped as the real controller clamps it; dropped while docked or lying, as the real controller drops it."""
        values = np.array([twist.linear.x, twist.linear.y, twist.angular.z])
        # as the real controller (operator.rs velocity): a non-finite twist is zero
        if not np.isfinite(values).all():
            values = np.zeros(len(values))
        limits = np.asarray(self.config.cmd_vel_limits)
        with self._lock:
            if self._battery.docked or self._lying:
                self._command = np.zeros(len(values))
                return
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
            self._world_offset_ns = sample.header.time_ns - sample.acquired_at_wall_ns
        if self._joint_sampling.due(sample.header):
            self.joint_state.publish(joints)
        self._update_battery(sample)

    def _update_battery(self, sample: WorldState) -> None:
        """Drain (or charge) the battery by what the body did since the last sample, and report it when due."""
        body = self.tf_frames[constants.BASE_FRAME]
        if body not in body_names(sample):
            return
        start = body_names(sample).index(body) * BODY_WIDTH
        x, y = sample.body_values[start : start + 2]
        with self._lock:
            if self._where is not None and self._where_ns is not None:
                walked = math.dist((x, y), self._where)
                dt = max(0, sample.header.time_ns - self._where_ns) / 1e9
                self._battery.update(walked, dt, (x, y))
            self._where, self._where_ns = (x, y), sample.header.time_ns
            if not self._battery_sampling.due(sample.header):
                return
            state = BatteryState(
                ts=sample.acquired_at_wall_ns / 1e9,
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
        """Leave the charger and stand ready to navigate, as the real controller's undock() ends in standup()."""
        with self._lock:
            self._battery.docked = False
            self._lying = False
        logger.info("M20 controller sim: undocked", percentage=self._battery.percentage)

    @rpc
    def standup(self) -> bool:
        """The twin stands whenever its policy runs; it follows cmd_vel again."""
        with self._lock:
            self._lying = False
        return True

    @rpc
    def liedown(self) -> bool:
        """Stop where it is: its policy keeps it standing (the twin has no lying pose), but it drops cmd_vel until standup()."""
        with self._lock:
            self._lying = True
            self._command = np.zeros_like(self._command)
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
        paths, values = joint_names(sample), joint_rows(sample)
        if self._world_names is None:
            prefix = f"{self.namespace}/" if self.namespace else ""
            found = {name.rpartition("/")[2]: name for name in paths if name.startswith(prefix)}
            missing = [name for name in self._names if name not in found]
            if missing:
                raise ValueError(f"the world has no M20 joints {missing} under {prefix!r}")
            self._world_names = tuple(found[name] for name in self._names)
        index = {name: i for i, name in enumerate(paths)}
        rows = [index[name] for name in self._world_names]
        # The ids its commands address, as this sample's producer assigned them.
        self._world_ids = tuple(sample.joint_ids[i] for i in rows)
        return JointState(
            ts=sample.acquired_at_wall_ns / 1e9,
            name=list(self._names),
            position=values[rows, 0].tolist(),
            velocity=values[rows, 1].tolist(),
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
                position, _, kp, kd = self._last_targets
                held = (position, np.zeros_like(position), kp, kd)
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
    ) -> tuple[NDArray[np.float64], ...]:
        """One policy step's (position, velocity, kp, kd) as rl_control sends them (state_machine.rs): leg positions, wheel velocities at kp 0."""
        runner = self._policy
        assert runner is not None
        q, w, a = imu.orientation, imu.angular_velocity, imu.linear_acceleration
        positions = np.asarray(joints.position, dtype=np.float64)
        # The Yesense twin's samples are in the body's axes, as the real controller reads them.
        state = RobotState(
            quat=np.array([q.w, q.x, q.y, q.z]),
            gyro=np.array([w.x, w.y, w.z]),
            accel=np.array([a.x, a.y, a.z]),
            q=positions,
            dq=np.asarray(joints.velocity, dtype=np.float64),
        )
        # cmd_vel is normalized as rl_deploy's HandlerVel does for the commanded gait; the runner slews and scales it back
        axes = real.real_steer_axes(REAL, self.config.gait, command)
        targets = runner.step(state, axes)
        wheels = self._wheels
        scale = np.where(wheels, 1.0, runner.gain_scale())
        kp, kd = runner.kp * scale, runner.kd * scale
        kp[wheels] = 0.0
        # The world refuses a target past a joint's range (the USD's limits): the legs' targets are held inside it.
        position = np.where(wheels, positions, np.clip(targets.q, *self._joint_range))
        velocity = np.zeros(len(positions))
        velocity[real.WHEELS] = targets.wheel_velocity
        self._zero_command_wheels(axes, positions, position, velocity, kp)
        return position, velocity, kp, kd

    def _zero_command_wheels(
        self,
        axes: NDArray[np.float64],
        q: NDArray[np.float64],
        position: NDArray[np.float64],
        velocity: NDArray[np.float64],
        kp: NDArray[np.float64],
    ) -> None:
        """The real controller's zero_command (state_machine.rs zero_command_wheels), in place: at a zero operator and slewed command the wheels' velocity targets lose their mean and the wheels are sprung back (hold_kp) to where they stopped."""
        zero = self.config.zero_command
        runner = self._policy
        assert runner is not None
        if axes.any() or not runner.command_zero or self._runner_name in zero["off_runners"]:
            self._wheel_hold = None
            return
        wheels = real.WHEELS
        if zero["cancel_wheel_drift"]:
            velocity[wheels] -= velocity[wheels].mean()
        if zero["hold_kp"] > 0.0 and self._runner_name not in zero.get("no_hold_runners", []):
            if self._wheel_hold is None:
                self._wheel_hold = q[wheels].copy()
            for group in map(list, WHEEL_HOLD_GROUPS[zero.get("hold", "wheels")]):
                error = (self._wheel_hold[group] - q[wheels[group]]).mean()
                kp[wheels[group]] = zero["hold_kp"]
                position[wheels[group]] = q[wheels[group]] + error

    def _joint_command(
        self,
        targets: tuple[NDArray[np.float64], ...],
        now: float,
    ) -> JointState:
        position, velocity, *_ = targets
        return JointState(
            ts=now, name=list(self._names), position=position.tolist(), velocity=velocity.tolist()
        )

    def _command_action(
        self,
        targets: tuple[NDArray[np.float64], ...],
        now_ns: int,
    ) -> ActionCommand:
        """The targets as the world's motor action on the world's clock: applied now (their readings' stamp has passed), valid for command_ttl_s."""
        assert self._clock_id is not None and self._world_ids is not None
        position, velocity, kp, kd = targets
        period_ns = round(1e9 / self.config.rate_hz)
        tick = now_ns // period_ns
        self._sequence = tick if self._sequence is None else max(self._sequence + 1, tick)
        based_on_ns = self._based_on_ns + self._world_offset_ns
        world_now_ns = now_ns + self._world_offset_ns
        joints = list(self._world_ids)
        rows = (
            ("position", position),
            ("velocity", velocity),
            ("kp", kp),
            ("kd", kd),
            ("effort", np.zeros(len(joints))),
        )
        return ActionCommand(
            header=SampleHeader(
                clock_id=self._clock_id,
                epoch=0,
                time_ns=world_now_ns,
                source_id=hashed_id(self.config.instance_name or "m20/controller"),
                sequence=self._sequence,
            ),
            based_on_time_ns=based_on_ns,
            apply_at_ns=based_on_ns,
            valid_until_ns=max(world_now_ns, based_on_ns) + round(self.config.command_ttl_s * 1e9),
            joint_commands_length=len(rows),
            joint_commands=[
                JointCommand(
                    interface_name=interface,
                    joint_ids_length=len(joints),
                    joint_ids=joints,
                    values_length=len(joints),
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
                "lying": self._lying,
            }
