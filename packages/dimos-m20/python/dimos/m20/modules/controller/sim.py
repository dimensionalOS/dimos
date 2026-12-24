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

"""A simulated M20 controller: its 16 motors in a simulated world, walked by its policy on cmd_vel as the real controller walks the robot, and the mounts its Airys, cameras and Yesense IMU ride on."""

import asyncio
from collections.abc import AsyncIterator
from functools import cache
import math
from pathlib import Path
import time
from typing import Any

import numpy as np
from pydantic import Field
from scipy.spatial.transform import Rotation
import tomllib

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.core.stream import In, Out
from dimos.m20.modules.controller.module import M20ControllerConfig
from dimos.m20.utils.constants import constants
from dimos.m20.utils.policy import LEG_JOINTS, M20_POLICY_JOINTS, M20Policy
from dimos.m20.utils.usd import M20_BODY, M20_MOUNTS, m20_sim_usd
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.robot.assets.model import UsdModel
from dimos.sim2.modules.body.module import SimBody, SimBodyConfig
from dimos.sim2.protocols.realtime import request_realtime
from dimos.sim2.protocols.sim import wall_ticks
from dimos.utils.logging_config import setup_logger
from dimos.utils.usd_utils.frames import usd_frame_pose

logger = setup_logger()

# The crate of the controller holds the file; a wheel has a copy next to this module (hatch_build.py).
_PACKAGED = Path(__file__).with_name("m20_controller.toml")
CONTROLLER_CONFIG = (
    _PACKAGED
    if _PACKAGED.is_file()
    else DIMOS_PROJECT_ROOT / "packages/dimos-m20/crates/dimos-m20-controller/m20_controller.toml"
)


def _policy_path() -> Path:
    from dimos.m20.utils.model import M20_POLICY

    return Path(M20_POLICY)


@cache
def _real_controller() -> dict[str, Any]:
    """The real controller's TOML: its policy limits, action clip and IMU timeout, which the twin keeps too."""
    return tomllib.loads(CONTROLLER_CONFIG.read_text())


def real_target_limits(joints: tuple[str, ...]) -> tuple[np.ndarray, np.ndarray]:
    """The real controller's clamp on each policy target (rl_deploy's limit_goal_pos_vel: leg positions, wheel velocities), for ``joints`` (<hardware>/<joint>): hipx widened at each end by policy_hipx_widen of its width."""
    robot = _real_controller()["robot"]
    widen = robot["policy_hipx_widen"]
    ranges = {}
    for name, low, high in zip(
        robot["joint_names"], robot["policy_limit_lower"], robot["policy_limit_upper"], strict=True
    ):
        joint = name.removesuffix("_joint")
        if joint.endswith("_hipx"):
            low, high = low * (1 + widen) - high * widen, high * (1 + widen) - low * widen
        ranges[joint] = (low, high)
    low_high = np.array([ranges[joint.partition("/")[2]] for joint in joints])
    return low_high[:, 0], low_high[:, 1]


def _real_action_clip() -> float:
    """The action clip of the runner the real controller enters rl_control on (its default gait)."""
    gait = M20ControllerConfig.model_fields["gait"].default
    (clip,) = (
        runner["action"]["clip"]
        for runner in _real_controller()["runners"].values()
        if gait in runner.get("gaits", ())
    )
    return float(clip)


# zero_command's hold groups (config.rs WheelHold): the wheels (fl, fr, hl, hr) whose mean position is held.
_WHEEL_HOLD_GROUPS = {
    "wheels": ((0,), (1,), (2,), (3,)),
    "sides": ((0, 2), (1, 3)),
    "common": ((0, 1, 2, 3),),
}


def _zero_command() -> dict[str, Any]:
    """The real controller's [states.rl_control.zero_command]: what it does with the wheels at a zero command."""
    return dict(_real_controller()["states"]["rl_control"]["zero_command"])


class M20ControllerSimConfig(SimBodyConfig):
    usd: UsdModel = Field(default_factory=m20_sim_usd)
    joint_names: tuple[str, ...] = tuple(f"m20/{joint}" for joint in M20_POLICY_JOINTS)
    # The policy's gains, as its motors run them: the legs held to a position, the wheels to a velocity.
    kp: tuple[float, ...] | None = tuple(M20Policy.kp)
    kd: tuple[float, ...] | None = tuple(M20Policy.kd)
    tf_frames_local: dict[str, str] = {"base_link": M20_BODY}
    # The walking policy (ONNX); None is the vendor's, fetched on start.
    policy_path: Path | None = None
    # The policy was trained stepping at 50 Hz.
    rate_hz: float = 50.0
    # Its policy steps and its readings are taken on real-time threads, as the real controller's policy runs at SCHED_FIFO (policy_fifo_priority): on a busy machine a normal thread waited 100-200 ms and the policy held its legs; off leaves the OS's normal scheduling.
    realtime_thread: bool = True
    # The share of each policy period the macOS kernel lets each of those threads compute before it drops it to normal priority for the rest of that period (MujocoSimConfig.realtime_cpu_share's role).
    realtime_cpu_share: float = 0.6
    # Seconds a cmd_vel is followed for, as on the real M20.
    command_timeout_s: float = constants.cmd_vel_timeout_s
    # The prim its imu samples come from, turned into its root link's axes for the policy.
    imu_frame: str = M20_MOUNTS.roles()["imu"]
    # The real controller's safety.imu_timeout_s: a joint state or IMU sample older than this (s, from its stamp) is not stepped on.
    reading_timeout_s: float = Field(
        default_factory=lambda: _real_controller()["safety"]["imu_timeout_s"]
    )
    # The real controller's zero_command (state_machine.rs zero_command_wheels): at a zero command the wheels' common-mode velocity target is cancelled and their positions held where they stopped, else the policy's wheel bias and any slope roll the robot away.
    zero_command: dict[str, Any] = Field(default_factory=_zero_command)


class M20ControllerSim(SimBody):
    """An M20 in a simulated world as the real controller: cmd_vel and imu in, joint_state and joint_command out; its policy steps only on fresh, finite readings, else holds its legs."""

    config: M20ControllerSimConfig
    mounts = M20_MOUNTS

    # The body IMU's samples, as the real controller reads the Yesense's: the policy's gyro and gravity.
    imu: In[Imu]  # type: ignore[assignment]
    cmd_vel: In[Twist]
    # What its policy commands the joints each step (leg positions, wheel velocities).
    joint_command: Out[JointState]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)
        self._policy: M20Policy | None = None
        self._joints: JointState | None = None
        self._imu: Imu | None = None
        self._command = np.zeros(3)
        self._command_until = -math.inf
        self._body_from_imu = Rotation.identity()
        self._limits = real_target_limits(self.config.joint_names)
        self._last_targets: np.ndarray | None = None
        # Each joint's kp for the command act() last gave (a held wheel's is zero_command's hold_kp).
        self._last_kp = np.array([kp for kp, _ in self._gains.values()])
        # zero_command's wheel positions, held since the command went to zero.
        self._wheel_hold: np.ndarray | None = None
        self._holding = False
        self._reading_realtime = False

    async def main(self) -> AsyncIterator[None]:
        policy = self.config.policy_path
        path = policy if policy is not None else await asyncio.to_thread(_policy_path)
        self._body_from_imu = await asyncio.to_thread(self._imu_rotation)
        self._policy = await asyncio.to_thread(M20Policy, path, _real_action_clip())
        unsubscribe = self.joint_state.subscribe(self._on_joint_state)
        async for _ in super().main():
            walking = asyncio.create_task(self._walk())
            yield
            walking.cancel()
        unsubscribe()

    def _imu_rotation(self) -> Rotation:
        usd = self.config.usd
        world_from_body = usd_frame_pose(usd.usd, M20_BODY, usd.asset_root)
        world_from_imu = usd_frame_pose(usd.usd, self.config.imu_frame, usd.asset_root)
        return Rotation.from_matrix((np.linalg.inv(world_from_body) @ world_from_imu)[:3, :3])

    def _on_joint_state(self, joints: JointState) -> None:
        self._joints = joints

    async def handle_imu(self, imu: Imu) -> None:
        self._imu = imu

    async def handle_cmd_vel(self, twist: Twist) -> None:
        self._command = np.array([twist.linear.x, twist.linear.y, twist.angular.z])
        self._command_until = time.time() + self.config.command_timeout_s

    def _on_frame(self, imu_in_body: Any) -> None:
        if not self._reading_realtime:
            self._reading_realtime = True
            self._request_realtime()
        super()._on_frame(imu_in_body)

    def _request_realtime(self) -> None:
        """Real-time scheduling for the calling thread, if configured."""
        if self.config.realtime_thread:
            request_realtime(1 / self.config.rate_hz, self.config.realtime_cpu_share)

    async def _walk(self) -> None:
        # The loop runs on this module's event loop thread, so every task on that loop shares the priority.
        self._request_realtime()
        async for _ in wall_ticks(self.config.rate_hz):
            command = self.act()
            if command is not None:
                await self.handle_position_command(command, kp=tuple(self._last_kp))
                self.joint_command.publish(command)

    def _readings(self, now: float) -> tuple[np.ndarray, Imu] | str:
        """Its joints' (position, velocity) in its joint order and the IMU sample to step on now, or why it cannot step."""
        joints, imu = self._joints, self._imu
        if self._policy is None or joints is None or imu is None:
            return "no joint state and IMU sample yet"
        age = now - min(joints.ts, imu.ts)
        if age > self.config.reading_timeout_s:
            return f"its readings are {age * 1e3:.0f} ms old"
        by_name = dict(
            zip(joints.name, zip(joints.position, joints.velocity, strict=True), strict=True)
        )
        missing = [name for name in self.config.joint_names if name not in by_name]
        if missing:
            return f"its joint_state lacks {missing}"
        readings = np.array([by_name[name] for name in self.config.joint_names], dtype=np.float64)
        q, w = imu.orientation, imu.angular_velocity
        if not (
            np.isfinite(readings).all()
            and all(map(math.isfinite, (q.x, q.y, q.z, q.w, w.x, w.y, w.z)))
        ):
            return "a reading is not finite"
        if math.hypot(q.x, q.y, q.z, q.w) < 0.5:
            return "the IMU's orientation is no rotation"
        return readings, imu

    def act(self) -> JointState | None:
        """One policy step on the latest joint states and IMU sample, as the joints' command; None until it has stepped once, its last targets with the wheels' velocities at zero while it cannot step."""
        names = list(self.config.joint_names)
        now = time.time()
        stepped_on = self._readings(now)
        if isinstance(stepped_on, str):
            if self._last_targets is None:
                return None
            if not self._holding:
                logger.warning(f"m20 controller sim: holding its legs, {stepped_on}")
                self._holding = True
            return JointState(
                ts=now,
                name=names,
                position=self._last_targets.tolist(),
                velocity=[0.0] * len(names),
            )
        self._holding = False
        readings, imu = stepped_on
        assert self._policy is not None
        q, w = imu.orientation, imu.angular_velocity
        world_from_body = Rotation.from_quat([q.x, q.y, q.z, q.w]) * self._body_from_imu.inv()
        gyro = self._body_from_imu.apply([w.x, w.y, w.z])
        gravity = world_from_body.inv().apply([0.0, 0.0, -1.0])
        command = self._command if now < self._command_until else np.zeros(3)
        targets = np.clip(
            self._policy.act(command, gyro, gravity, readings[:, 0], readings[:, 1]), *self._limits
        )
        legs = np.arange(len(targets)) < LEG_JOINTS
        # The legs go to their targets; the wheels' targets are velocities, with their positions left free.
        position = np.where(legs, targets, readings[:, 0])
        velocity = np.where(legs, 0.0, targets)
        kp = np.array([kp for kp, _ in self._gains.values()])
        self._zero_command_wheels(command, readings[:, 0], position, velocity, kp)
        self._last_targets = position
        self._last_kp = kp
        return JointState(
            ts=now, name=names, position=position.tolist(), velocity=velocity.tolist()
        )

    def _zero_command_wheels(
        self,
        command: np.ndarray,
        q: np.ndarray,
        position: np.ndarray,
        velocity: np.ndarray,
        kp: np.ndarray,
    ) -> None:
        """The real controller's zero_command (state_machine.rs zero_command_wheels), on this step's wheel targets in place: at a zero command the 4 wheel velocity targets lose their mean and the wheels are sprung back (hold_kp) to their positions at the stop."""
        zero_command = self.config.zero_command
        if command.any():
            self._wheel_hold = None
            return
        wheels = np.arange(LEG_JOINTS, len(velocity))
        if zero_command["cancel_wheel_drift"]:
            velocity[wheels] -= velocity[wheels].mean()
        hold_kp = zero_command["hold_kp"]
        if hold_kp > 0.0:
            if self._wheel_hold is None:
                self._wheel_hold = q[wheels].copy()
            for group in map(list, _WHEEL_HOLD_GROUPS[zero_command.get("hold", "wheels")]):
                error = (self._wheel_hold[group] - q[wheels[group]]).mean()
                kp[wheels[group]] = hold_kp
                position[wheels[group]] = q[wheels[group]] + error
