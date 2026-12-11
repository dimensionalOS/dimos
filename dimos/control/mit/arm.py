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

"""The MIT arm layer: gains, floating joints, gravity and fitted masses, over any motors.

:class:`MitArm` drives a :class:`~dimos.control.mit.robot.MitRobot` joint by
joint in MIT mode and exposes :meth:`MitArm.enable`, :meth:`MitArm.command`,
:meth:`MitArm.read` and :meth:`MitArm.disable`. A subclass gives it the wire:
how to open, energize and close the motors, send one tick of MIT rows and
sample every joint (``DamiaoArm`` for Damiao motors).

Calibration changes how each joint is held, never where it is told to go:
:meth:`MitArm.apply_calibration` puts a calibration file's gains and link
masses in place, and :meth:`MitArm.set_gains` and :meth:`MitArm.set_float`
change one joint live until the next :meth:`MitArm.hold`. The torque of every
MIT row is clipped to its joint's frame in ``MitArm._send``.
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
import math
from typing import ClassVar, NamedTuple

import numpy as np
from numpy.typing import NDArray
import pinocchio

from dimos.control.calibration._inertial import (
    LinkInertial,
    apply_inertial_overrides,
)
from dimos.control.mit.robot import MitJoint, MitRobot
from dimos.robot.assets.model import RobotModel
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

#: The kp and kd ranges an MIT frame encodes (Damiao's, and the Piper's JointMitCtrl).
MIT_KP_MAX = 500.0
MIT_KD_MAX = 5.0


class PhysicalModel:
    """Numerical arm model: exact joint coordinates and gravity.

    Args:
        robot_model: The mass-bearing URDF.
        joint_names: The arm joints in motor order; every other joint is
            locked at its neutral position.
        gravity_comp: Whether :meth:`gravity` computes torques or returns zeros.
        inertial_overrides: Fitted mass and centre of mass by link body, e.g.
            from ``calibration.schema.to_inertial_overrides``. They replace the
            URDF values after the other joints are locked, so a body is the
            link plus the links merged into it.
    """

    def __init__(
        self,
        robot_model: RobotModel,
        joint_names: list[str],
        *,
        gravity_comp: bool,
        inertial_overrides: Mapping[str, LinkInertial] | None = None,
    ) -> None:
        self._gravity_comp = gravity_comp
        self._names = tuple(joint_names)
        model = pinocchio.buildModelFromXML(robot_model.load().xml)
        locked = [
            index
            for index, name in enumerate(model.names)
            if index and str(name) not in self._names
        ]
        if locked:
            model = pinocchio.buildReducedModel(model, locked, pinocchio.neutral(model))
        count = len(self._names)
        if model.nq != count or model.nv != count:
            raise ValueError("physical model dimensions do not match angular joints")
        if tuple(str(name) for name in model.names[1:]) != self._names:
            raise ValueError("physical model joint order does not match angular joints")
        overrides = dict(inertial_overrides or {})
        if overrides:
            unknown = sorted(
                name for name in overrides if not model.existFrame(name, pinocchio.FrameType.BODY)
            )
            if unknown:
                raise ValueError(f"inertial overrides name links the arm model lacks: {unknown}")
            for name, inertial in overrides.items():
                if not math.isfinite(inertial.mass_kg) or not np.isfinite(inertial.com_m).all():
                    raise ValueError(f"inertial override for {name!r} is not finite")
            apply_inertial_overrides(model, overrides)
        self._overrides = overrides
        self._model = model
        self._data = model.createData()

    @property
    def inertial_overrides(self) -> dict[str, LinkInertial]:
        """The link bodies whose URDF mass and centre of mass were replaced."""
        return dict(self._overrides)

    def gravity(self, positions: NDArray[np.float64]) -> NDArray[np.float64]:
        """Gravity torques for a measured arm pose, or zeros without compensation."""
        if positions.shape != (len(self._names),) or not np.isfinite(positions).all():
            raise ValueError("arm feedback contains non-finite or invalid positions")
        gravity = (
            np.asarray(
                pinocchio.computeGeneralizedGravity(self._model, self._data, positions),
                dtype=np.float64,
            )
            if self._gravity_comp
            else np.zeros(len(self._names))
        )
        if gravity.shape != positions.shape or not np.isfinite(gravity).all():
            raise ValueError("gravity compensation produced invalid torques")
        return gravity


@dataclass(frozen=True, slots=True)
class ArmReading:
    """One synchronous sample of every commanded joint, in ``joint_names`` order.

    Attributes:
        position: Measured positions; a jaw's comes from its opening.
        velocity: Measured velocities; 0 for a jaw.
        effort: The torque each arm motor reports it is producing, N m,
            never the commanded one; 0 for a jaw.
    """

    position: list[float]
    velocity: list[float]
    effort: list[float]


class Impedance(NamedTuple):
    """How one arm joint is driven besides its target position. None keeps the default."""

    velocity: float | None = None  # target speed, rad/s; None is 0
    effort: float | None = None  # extra torque on top of gravity, Nm; None is 0
    stiffness: float | None = None  # spring strength, Nm/rad; None is the joint's kp
    damping: float | None = None  # damper strength, Nm·s/rad; None is the joint's kd


class MitArm(ABC):
    """One robot's arm joints driven in MIT mode: enable, command, read and disable it.

    Each joint is held with its gains (see :meth:`get_gains`) at its target,
    with the gravity torque of the measured pose as feedforward. Gripper
    joints come after the arm joints in ``joint_names``; the wire drives them.

    Args:
        robot: The joints, their frames and gains, and the models to use.
        teach: Command zero stiffness with the robot's ``teach_kd`` damping,
            and keep re-sending gravity torques from the reader so they never
            go stale.
    """

    #: What the motors are called in messages, e.g. "Damiao".
    label: ClassVar[str] = "MIT"

    def __init__(self, robot: MitRobot, *, teach: bool = False) -> None:
        self._robot = robot
        self._teach = teach
        if teach and robot.teach_kd is None:
            raise ValueError("teaching needs teach_kd in the robot data")
        # The wire is open: positions can be read.
        self._wired = False
        self._physical: PhysicalModel | None = None
        self._targets: dict[str, float] = {}
        # Arm joint -> its numbers from the last command; absent means the defaults.
        self._impedance: dict[str, Impedance] = {}
        self._active = False
        # How each arm joint is held, from the bottom layer up: the robot's
        # defaults, a calibration's gains, then live overrides while tuning.
        self._calibration_gains: dict[str, tuple[float, float]] = {}
        self._gain_overrides: dict[str, tuple[float, float]] = {}
        # Joints floating with zero stiffness, by joint, with their damping.
        self._floating: dict[str, float] = {}
        self._inertial_overrides: dict[str, LinkInertial] = {}
        # Each arm joint's frame torque range and rated torque, N m, joint order.
        self._torque_limits: NDArray[np.float64] | None = None
        self._rated_torques: NDArray[np.float64] | None = None
        # Joints whose torque is clipped now; logged as each one enters.
        self._saturated: set[str] = set()

    @property
    def robot(self) -> MitRobot:
        return self._robot

    @property
    def joint_names(self) -> list[str]:
        return list(self._robot.joint_names)

    @property
    def active(self) -> bool:
        """Whether the motors are enabled and accepting commands."""
        return self._active

    @property
    def floating(self) -> dict[str, float]:
        """The joints floating with zero stiffness, with the damping each floats with."""
        return dict(self._floating)

    @property
    def inertial_overrides(self) -> dict[str, LinkInertial]:
        """The link masses the gravity model uses instead of the URDF's."""
        return dict(self._inertial_overrides)

    @property
    def rated_torques(self) -> dict[str, float]:
        """Each arm joint's rated torque by joint, N m, never above its frame's range."""
        _, rated = self._torque_tables()
        return dict(zip(self._robot.arm_joint_names, rated.tolist(), strict=True))

    def connect(self) -> None:
        """Build the gravity model and open the wire."""
        self._physical = PhysicalModel(
            self._robot.gravity_model,
            self._robot.arm_joint_names,
            gravity_comp=self._robot.gravity,
            inertial_overrides=self._inertial_overrides,
        )
        # A joint without a known torque range fails here, before the wire opens.
        self._torque_tables()
        self._open()
        self._wired = True

    def enable(self) -> None:
        """Check limits and gravity, then energize the motors, holding every joint where it is."""
        if not self._wired:
            raise RuntimeError(f"{self.label} robot is disconnected")
        # Fail before the motors move: a bad pose or model must not energize.
        assert self._physical is not None
        self._physical.gravity(self._arm_positions())
        self._energize()
        self._active = True
        self._targets = dict(zip(self.joint_names, self._sample().position, strict=True))

    def command(
        self, targets: Mapping[str, float], impedance: Mapping[str, Impedance] | None = None
    ) -> None:
        """Merge position targets by joint name and send one MIT tick.

        Args:
            targets: Joint name to target position, in rad, or m for a sliding
                jaw. A joint left out keeps its last target.
            impedance: Arm joint name to its speed, extra torque, stiffness and
                damping. Replaces what the previous command set: a joint left
                out, or every joint when None, gets its usual kp and kd (see
                :meth:`get_gains`), no target speed and no extra torque. A
                joint named here without a target is aimed where it is
                measured now, so its spring adds no force.
        """
        impedance = dict(impedance or {})
        unknown = set(targets) - set(self.joint_names)
        if unknown:
            raise ValueError(f"unknown {self.label} joints: {sorted(unknown)}")
        not_arm = set(impedance) - set(self._robot.arm_joint_names)
        if not_arm:
            raise ValueError(
                f"only arm joints take speed, torque, stiffness or damping: {sorted(not_arm)}"
            )
        if not self._wired or not self._active:
            raise RuntimeError(f"{self.label} robot is inactive")
        measured = dict(zip(self._robot.arm_joint_names, self._arm_positions(), strict=True))
        self._targets.update({name: measured[name] for name in impedance if name not in targets})
        self._targets.update(targets)
        self._impedance = impedance
        self._send()

    def hold(self) -> None:
        """Undo every live change and hold every joint where it is now; the calibration stays.

        Floating joints, gain overrides and the last command's impedance are
        dropped, so each joint is held with the calibration's gains, else the
        robot's defaults, and gravity torque alone. The next :meth:`command`
        moves the arm again.
        """
        undone = sorted({*self._floating, *self._gain_overrides})
        if undone:
            logger.info(f"{self.label} live gains and floating of {undone} undone")
        self._floating.clear()
        self._gain_overrides.clear()
        self._impedance = {}
        if not self._wired or not self._active:
            return
        self._targets = dict(zip(self.joint_names, self._sample().position, strict=True))
        self._send()

    def read(self) -> ArmReading:
        """Sample every joint; while teaching or floating, also refresh the gravity torques."""
        reading = self._sample()
        if (self._teach or self._floating) and self._active:
            # The coordinator may go quiet while an operator moves the arm. The
            # MIT torque slot must still follow the new pose, so re-send it.
            self._send()
        return reading

    def get_gains(self) -> dict[str, tuple[float, float]]:
        """Each arm joint's holding gains, (kp, kd), in joint order.

        A live override from :meth:`set_gains`, else the calibration's gains,
        else the robot's defaults. Teaching and floating hold a joint with zero
        stiffness instead without changing these, so restoring what this
        returns never leaves a joint limp.
        """
        return {
            joint.name: self._hold_gains(joint.name, (float(joint.kp), float(joint.kd)))
            for joint in self._mit_joints()
        }

    def set_gains(self, joint: str, kp: float, kd: float) -> None:
        """Hold ``joint`` with ``kp`` and ``kd`` until the next :meth:`hold`, sent at once.

        A floating joint is held again where it is now. Gains outside the MIT
        frame's range raise ``ValueError`` (:func:`check_mit_gains`).
        """
        index = self._arm_index(joint)
        check_mit_gains(joint, kp, kd)
        if self._floating.pop(joint, None) is not None and self._wired:
            self._targets[joint] = float(self._arm_positions()[index])
        self._gain_overrides[joint] = (float(kp), float(kd))
        logger.info(f"{self.label} {joint} gains kp {kp:g}, kd {kd:g}")
        self._resend()

    def set_float(self, joint: str, kd: float) -> None:
        """Let ``joint`` float with zero stiffness and ``kd`` damping until the next :meth:`hold`.

        Its gravity torque is still applied, so it stays where a hand leaves
        it. A robot that does not compensate gravity raises ``ValueError``:
        nothing would hold the joint up.
        """
        self._arm_index(joint)
        check_mit_gains(joint, 0.0, kd)
        if not self._robot.gravity:
            raise ValueError(
                f"{self.label} {joint} cannot float: this robot does not compensate gravity"
            )
        self._floating[joint] = float(kd)
        logger.info(f"{self.label} {joint} floating with kd {kd:g}")
        self._resend()

    def gravity(
        self,
        inertial_overrides: Mapping[str, LinkInertial] | None = None,
        positions: Sequence[float] | None = None,
    ) -> dict[str, float]:
        """Each arm joint's gravity torque, N m, as :meth:`command` would send it.

        Args:
            inertial_overrides: Link masses to use instead of the current
                ones, e.g. a calibration's; checked as
                :meth:`apply_calibration` checks them.
            positions: An arm pose in joint order, rad; defaults to the
                measured one, which needs a connected robot.

        Zeros on a robot that does not compensate gravity.
        """
        physical = self._physical
        if inertial_overrides is not None or physical is None:
            physical = PhysicalModel(
                self._robot.gravity_model,
                self._robot.arm_joint_names,
                gravity_comp=self._robot.gravity,
                inertial_overrides=(
                    self._inertial_overrides if inertial_overrides is None else inertial_overrides
                ),
            )
        if positions is None:
            if not self._wired:
                raise RuntimeError(f"{self.label} robot is disconnected")
            pose = self._arm_positions()
        else:
            pose = np.asarray(positions, dtype=np.float64)
        torques = physical.gravity(pose)
        return dict(zip(self._robot.arm_joint_names, torques.tolist(), strict=True))

    def check_calibration(
        self,
        gains: Mapping[str, tuple[float, float]],
        inertial_overrides: Mapping[str, LinkInertial],
    ) -> None:
        """Raise ``ValueError`` if :meth:`apply_calibration` would refuse these."""
        self._prepare_calibration(gains, inertial_overrides)

    def apply_calibration(
        self,
        gains: Mapping[str, tuple[float, float]],
        inertial_overrides: Mapping[str, LinkInertial],
    ) -> None:
        """Hold the named joints with these gains and use these link masses for gravity.

        Replaces the previous calibration as a whole and drops every live
        change, so the arm runs exactly this one; a floating joint is held
        where it is. Everything is checked first: an unknown joint or link, a
        non-finite value or a gain outside the MIT range raises ``ValueError``
        and leaves the arm as it was. Sent at once when enabled.
        """
        physical = self._prepare_calibration(gains, inertial_overrides)
        if self._wired:
            measured = self._arm_positions()
            for joint in self._floating:
                self._targets[joint] = float(measured[self._arm_index(joint)])
        self._calibration_gains = dict(gains)
        self._gain_overrides.clear()
        self._floating.clear()
        self._inertial_overrides = dict(inertial_overrides)
        if self._physical is not None:
            # Before connect, connect builds the model with these overrides.
            self._physical = physical
        self._resend()

    def disable(self) -> None:
        """De-energize the motors. Safe before enable and after a fault."""
        self._active = False
        if self._wired:
            self._close()

    @abstractmethod
    def _open(self) -> None:
        """Open the wire to the motors; called once, before any other wire call."""

    @abstractmethod
    def _energize(self) -> None:
        """Turn the motors on in MIT mode, without moving any joint."""

    @abstractmethod
    def _close(self) -> None:
        """De-energize the motors; may be called again, and after a failure."""

    @abstractmethod
    def _arm_positions(self) -> NDArray[np.float64]:
        """The arm joints' latest positions, rad, in ``arm_joint_names`` order."""

    @abstractmethod
    def _write(self, rows: NDArray[np.float64], grippers: Mapping[str, float]) -> None:
        """Send one tick: a (kp, kd, position, velocity, torque) row per arm joint, in joint
        order, and each gripper joint's target position. Check every target before sending."""

    @abstractmethod
    def _measure(self) -> ArmReading:
        """Sample every joint in ``joint_names`` order."""

    def _mit_joints(self) -> list[MitJoint]:
        joints = self._robot.mit_joints()
        if [joint.name for joint in joints] != self._robot.arm_joint_names:
            raise ValueError("the robot's MIT joints must be its arm joints, in order")
        return joints

    def _arm_index(self, joint: str) -> int:
        names = self._robot.arm_joint_names
        if joint not in names:
            raise ValueError(
                f"{joint!r} is not an arm joint of this {self.label} robot; it has {names}"
            )
        return names.index(joint)

    def _hold_gains(self, joint: str, default: tuple[float, float]) -> tuple[float, float]:
        """A live override, else the calibration's gains, else ``default`` (the robot's)."""
        for layer in (self._gain_overrides, self._calibration_gains):
            if joint in layer:
                return layer[joint]
        return default

    def _wire_gains(
        self, index: int, joint: str, default: tuple[float, float]
    ) -> tuple[float, float]:
        """The gains a joint is sent with: teaching, then floating, then holding."""
        if self._teach:
            assert self._robot.teach_kd is not None
            return 0.0, float(self._robot.teach_kd[index])
        if joint in self._floating:
            return 0.0, self._floating[joint]
        return self._hold_gains(joint, default)

    def _torque_tables(self) -> tuple[NDArray[np.float64], NDArray[np.float64]]:
        """Each arm joint's frame torque range and rated torque, N m, in joint order.

        Built once, at connect at the latest.
        """
        if self._torque_limits is None or self._rated_torques is None:
            joints = self._mit_joints()
            limits = np.asarray([joint.torque_limit_nm for joint in joints], dtype=np.float64)
            rated = np.asarray([joint.rated_torque_nm for joint in joints], dtype=np.float64)
            self._torque_limits = limits
            self._rated_torques = np.minimum(rated, limits)
        return self._torque_limits, self._rated_torques

    def _prepare_calibration(
        self,
        gains: Mapping[str, tuple[float, float]],
        inertial_overrides: Mapping[str, LinkInertial],
    ) -> PhysicalModel:
        for joint, (kp, kd) in gains.items():
            self._arm_index(joint)
            check_mit_gains(joint, kp, kd)
        physical = PhysicalModel(
            self._robot.gravity_model,
            self._robot.arm_joint_names,
            gravity_comp=self._robot.gravity,
            inertial_overrides=inertial_overrides,
        )
        if self._wired:
            # The new masses must give finite torques at the measured pose.
            physical.gravity(self._arm_positions())
        return physical

    def _resend(self) -> None:
        """Send changed gains or torques at once; before enable they apply from enable."""
        if self._wired and self._active:
            self._send()

    def _send(self) -> None:
        if not self._wired or not self._active:
            raise RuntimeError(f"{self.label} robot is inactive")
        missing = [name for name in self.joint_names if name not in self._targets]
        if missing:
            raise RuntimeError(f"no target for {self.label} joints: {missing}")
        measured = self._arm_positions()
        arm_names = self._robot.arm_joint_names
        # A floating joint is wherever the hand left it; its target follows,
        # so holding it again never pulls it back.
        for joint in self._floating:
            self._targets[joint] = float(measured[arm_names.index(joint)])
        positions = [self._targets[name] for name in self.joint_names]
        if not np.isfinite(positions).all():
            raise ValueError("position command contains non-finite values")
        assert self._physical is not None
        gravity = self._physical.gravity(measured)
        limits, _ = self._torque_tables()
        values: list[list[float]] = []
        for index, frame in enumerate(self._mit_joints()):
            kp, kd = self._wire_gains(index, frame.name, (frame.kp, frame.kd))
            each = self._impedance.get(frame.name, Impedance())
            # The motor applies kp * (q - measured q) + kd * (dq - measured dq) + tau.
            values.append(
                [
                    kp if each.stiffness is None else each.stiffness,
                    kd if each.damping is None else each.damping,
                    positions[index],
                    each.velocity or 0.0,
                    gravity[index] + (each.effort or 0.0),
                ]
            )
        rows = np.asarray(values, dtype=np.float64)
        if not np.isfinite(rows).all():
            raise ValueError(f"{self.label} arm command contains non-finite values")
        for name, tau, limit in zip(arm_names, rows[:, 4], limits, strict=True):
            if abs(tau) <= limit:
                self._saturated.discard(name)
            elif name not in self._saturated:
                self._saturated.add(name)
                logger.warning(
                    f"{self.label} {name} torque {tau:+.2f} N m saturated at the motor's "
                    f"{limit:g} N m MIT range"
                )
        rows[:, 4] = np.clip(rows[:, 4], -limits, limits)
        count = len(arm_names)
        grippers = dict(zip(self.joint_names[count:], positions[count:], strict=True))
        self._write(rows, grippers)

    def _sample(self) -> ArmReading:
        if not self._wired:
            raise RuntimeError(f"{self.label} robot is disconnected")
        reading = self._measure()
        if not np.isfinite([reading.position, reading.velocity, reading.effort]).all():
            raise RuntimeError(f"{self.label} feedback contains non-finite values")
        return reading


def check_mit_gains(joint: str, kp: float, kd: float) -> None:
    """Raise ``ValueError`` unless 0 <= kp <= ``MIT_KP_MAX`` and 0 <= kd <= ``MIT_KD_MAX``."""
    if not (0.0 <= kp <= MIT_KP_MAX and 0.0 <= kd <= MIT_KD_MAX):
        raise ValueError(
            f"{joint} gains kp={kp}, kd={kd} are outside the MIT range "
            f"0 <= kp <= {MIT_KP_MAX:g}, 0 <= kd <= {MIT_KD_MAX:g}"
        )
