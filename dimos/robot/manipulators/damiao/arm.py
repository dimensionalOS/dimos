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

"""Damiao motors under the MIT arm layer: native buses, grippers and feedback.

``DamiaoArm`` is the :class:`~dimos.control.mit.arm.MitArm` whose wire is the
vendor SDK (``can_motor_control``): it builds the native robot from plain
:class:`~dimos.robot.manipulators.damiao.robot.DamiaoRobot` data and CAN
selectors, sends each tick's MIT rows bus by bus, and drives each gripper by
its opening. Gains, floating, gravity and calibration live in ``MitArm``.
"""

from __future__ import annotations

from collections.abc import Mapping, Sequence
import sys
from typing import Any

import can_motor_control
from can_motor_control import damiao
import numpy as np
from numpy.typing import NDArray

from dimos.control.mit.arm import ArmReading, MitArm
from dimos.robot.manipulators.damiao.robot import (
    DamiaoBus,
    DamiaoMotor,
    DamiaoProfile,
    DamiaoRobot,
)

#: Native Damiao motor types a robot may name in its data.
MOTOR_TYPES: dict[str, Any] = {
    "DM4310": damiao.MotorType.DM4310,
    "DM4340": damiao.MotorType.DM4340,
    "DM8009": damiao.MotorType.DM8009,
}


class DamiaoArm(MitArm):
    """One Damiao robot on its buses: enable, command, read and disable it.

    Each jaw is read and commanded as its URDF finger joint, in that joint's
    unit (m or rad). The joint's URDF range maps linearly onto the SDK's
    opening, from 0 (closed) to the gripper's ``open_limit`` at the joint's
    ``open_at`` end; an opening beyond the limit reads as that end.

    Args:
        robot: The motors, gains, gripper settings and models to use.
        can_ports: One explicitly selected CAN interface or bridge serial
            number per bus, in the robot's bus order.
        teach: Command zero stiffness with the robot's ``teach_kd`` damping,
            expose its passive grippers, and keep re-sending gravity torques
            from the reader so they never go stale.
    """

    label = "Damiao"

    def __init__(
        self,
        robot: DamiaoRobot,
        can_ports: Sequence[str],
        *,
        teach: bool = False,
    ) -> None:
        self._ports = list(can_ports)
        if len(self._ports) != len(robot.buses) or any(not port.strip() for port in self._ports):
            raise ValueError("CAN selectors must cover exactly the robot buses")
        if len(set(self._ports)) != len(self._ports):
            raise ValueError("CAN selectors must be distinct")
        super().__init__(robot, teach=teach)
        self._damiao = robot
        # Jaws follow the hand only while teaching; otherwise they hold their
        # commanded opening.
        self._passive = robot.passive_grippers if teach else frozenset()
        self._native: can_motor_control.Robot | None = None
        self._arms: dict[str, can_motor_control.Arm] = {}
        self._grippers: dict[str, can_motor_control.Gripper] = {}
        # Each gripper joint's (closed, open) positions.
        self._travel: dict[str, tuple[float, float]] = {}

    @property
    def robot(self) -> DamiaoRobot:
        return self._damiao

    def _open(self) -> None:
        self._travel = self._damiao.gripper_travel()
        native = self._build()
        self._native = native
        native.connect()
        for bus in self._damiao.buses:
            group = native[bus.name]
            if not isinstance(group, can_motor_control.Arm):
                raise TypeError(f"native group {bus.name!r} is not an Arm")
            self._arms[bus.name] = group
        for bus in self._damiao.buses:
            if bus.gripper is None:
                continue
            group = native[bus.gripper.name]
            if not isinstance(group, can_motor_control.Gripper):
                raise TypeError(f"native group {bus.gripper.name!r} is not a Gripper")
            self._grippers[bus.gripper.name] = group

    def _energize(self) -> None:
        assert self._native is not None
        for arm in self._arms.values():
            arm.set_mode("mit")
        self._native.enable()
        self._enable_passive_grippers()
        # Calibration at enable leaves each jaw on its open stop; bring a limited jaw in.
        for gripper in self._damiao.grippers:
            if gripper.name not in self._passive and gripper.open_limit < 1.0:
                self._grippers[gripper.name].set_opening(gripper.open_limit)

    def _close(self) -> None:
        if self._native is not None:
            self._native.disable()

    def _arm_positions(self) -> NDArray[np.float64]:
        return np.concatenate([arm.positions().astype(np.float64) for arm in self._arms.values()])

    def _write(self, rows: NDArray[np.float64], grippers: Mapping[str, float]) -> None:
        native = self._native
        assert native is not None
        openings: dict[str, float] = {}
        for gripper in self._damiao.grippers:
            if gripper.name in self._passive:
                continue
            closed, opened = self._travel[gripper.joint]
            target = grippers[gripper.joint]
            opening = (target - closed) / (opened - closed)
            if not 0 <= opening <= 1:
                raise ValueError(f"{gripper.joint} target {target} is outside its URDF range")
            # The joint's open end is the jaw's open limit, not its stop.
            openings[gripper.name] = opening * gripper.open_limit
        offset = 0
        for bus in self._damiao.buses:
            self._arms[bus.name].mit_control(rows[offset : offset + len(bus.arm)])
            offset += len(bus.arm)
        for name, group in self._grippers.items():
            if name in self._passive:
                group.mit_control(0.0, 0.0, float(group.motor.position), 0.0, 0.0)
            else:
                group.set_opening(openings[name])
        native.tick(1_000)

    def _measure(self) -> ArmReading:
        native = self._native
        if native is None:
            raise RuntimeError("Damiao robot is disconnected")
        native.refresh()
        native.tick(1_000)
        q: list[float] = []
        dq: list[float] = []
        tau: list[float] = []
        for bus in self._damiao.buses:
            group = self._arms[bus.name]
            arrays = [group.positions(), group.velocities(), group.torques()]
            if any(len(array) != len(bus.arm) for array in arrays):
                raise RuntimeError(f"native arm {bus.name!r} returned the wrong state length")
            for output, array in zip((q, dq, tau), arrays, strict=True):
                output.extend(array.astype(np.float64).tolist())
        for gripper in self._damiao.grippers:
            opening = float(self._grippers[gripper.name].opening) if self._active else 0.0
            if not np.isfinite(opening) or not 0 <= opening <= 1:
                raise RuntimeError(f"gripper {gripper.name!r} returned invalid opening {opening}")
            # Beyond the open limit (at the stop, e.g. after calibration) reads as fully open.
            opening = min(1.0, opening / gripper.open_limit)
            closed, opened = self._travel[gripper.joint]
            q.append(closed * (1.0 - opening) + opened * opening)
            dq.append(0.0)
            tau.append(0.0)
        return ArmReading(position=q, velocity=dq, effort=tau)

    def _make_can_bus(self, port: str) -> Any:
        if port.startswith("/dev/"):
            return can_motor_control.DmSerialBus(port)
        if sys.platform == "linux":
            return can_motor_control.SocketCanBus(port)
        if sys.platform == "darwin":
            return can_motor_control.GsUsbBus(
                vendor_id=0x1D50, product_id=0x606F, serial_number=port
            )
        raise RuntimeError(f"Damiao CAN transport is unsupported on {sys.platform}")

    def _make_profiles(self) -> dict[DamiaoProfile, Any]:
        """Build each custom firmware profile once, in motor declaration order."""
        profiles: dict[DamiaoProfile, Any] = {}
        motors = [
            motor
            for bus in self._damiao.buses
            for motor in [
                *bus.arm,
                *([bus.gripper.motor] if bus.gripper is not None else []),
            ]
        ]
        for motor in motors:
            profile = motor.profile
            if profile is None or profile in profiles:
                continue
            profile_type = getattr(damiao, "MotorProfile", None)
            if profile_type is None:
                raise RuntimeError(
                    "MetalConnection requires can-motor-control>=0.0.11 with custom "
                    "MotorProfile support; stock DM profiles use incompatible firmware scaling"
                )
            profiles[profile] = profile_type(
                profile.code, p_max=profile.p_max, v_max=profile.v_max, t_max=profile.t_max
            )
        return profiles

    def _motor_spec(self, motor: DamiaoMotor, profiles: dict[DamiaoProfile, Any]) -> Any:
        if motor.profile is not None:
            return can_motor_control.MotorSpec(
                motor.name, profiles[motor.profile], motor.send_id, motor.reply_id
            )
        motor_type = MOTOR_TYPES.get(motor.type)
        if motor_type is None:
            raise ValueError(f"unknown Damiao motor type {motor.type!r} for {motor.name!r}")
        return can_motor_control.MotorSpec(motor.name, motor_type, motor.send_id, motor.reply_id)

    def _build(self) -> can_motor_control.Robot:
        profiles = self._make_profiles()
        builder = can_motor_control.Robot.builder()
        for bus, port in zip(self._damiao.buses, self._ports, strict=True):
            builder.add_bus(bus.name, self._make_can_bus(port), self._codec(bus, profiles))
            builder.add_arm(
                bus.name,
                bus=bus.name,
                motors=[self._motor_spec(motor, profiles) for motor in bus.arm],
            )
            if bus.gripper is not None:
                builder.add_gripper(
                    bus.gripper.name,
                    bus=bus.name,
                    motor=self._motor_spec(bus.gripper.motor, profiles),
                    opening_direction=bus.gripper.opening,
                    default_current=bus.gripper.current,
                    **(
                        {"calibration_travel": bus.gripper.calibration_travel}
                        if bus.gripper.calibration_travel is not None
                        else {}
                    ),
                )
        return builder.build()

    def _codec(self, bus: DamiaoBus, profiles: dict[DamiaoProfile, Any]) -> Any:
        used = list(
            dict.fromkeys(profiles[motor.profile] for motor in bus.arm if motor.profile is not None)
        )
        if bus.gripper is not None and bus.gripper.motor.profile is not None:
            profile = profiles[bus.gripper.motor.profile]
            if profile not in used:
                used.append(profile)
        return damiao.DamiaoCodec(profiles=used) if used else damiao.DamiaoCodec()

    def _passive_gripper_names(self) -> list[str]:
        return [gripper.name for gripper in self._damiao.grippers if gripper.name in self._passive]

    def _enable_passive_grippers(self) -> None:
        """Enable passive jaws in MIT mode with zero stiffness and torque."""
        for name in self._passive_gripper_names():
            gripper = self._grippers[name]
            gripper.set_mode("mit")
            gripper.enable()
            gripper.mit_control(0.0, 0.0, float(gripper.motor.position), 0.0, 0.0)
        if self._passive:
            assert self._native is not None
            self._native.tick(1_000)
