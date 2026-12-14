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

"""Gripper intent policy for an ordinary configured set of joints."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass
import math
import threading
from typing import TYPE_CHECKING, Any, Literal

from dimos.control.connection_source import ConnectionSource
from dimos.control.task import (
    BaseControlTask,
    ControlMode,
    CoordinatorState,
    JointCommandOutput,
    ResourceClaim,
)
from dimos.control.tasks.gripper_task.settle import (
    SETTLE_TOLERANCE,
    SettleDetector,
    SettleState,
)
from dimos.protocol.service.spec import BaseConfig
from dimos.utils.logging_config import setup_logger

if TYPE_CHECKING:
    from dimos.msgs.std_msgs.Float32 import Float32

logger = setup_logger()

# 0.0 = fully closed, 1.0 = fully open on every scalar API.
_CLOSED = 0.0
_OPEN = 1.0

OpenAt = Literal["lower", "upper"]


@dataclass
class GripperControlTaskConfig:
    """Configuration for the gripper task.

    Attributes:
        joint_names: Ordinary joints this task owns, in command order.
        priority: Priority for arbitration.
        hold_duration: Seconds to keep emitting a target; 0.0 holds forever.
        open_at: Which end of each joint's position range is fully open,
            "upper" or "lower"; the other end is fully closed.
        travel: Each joint's (closed, open) positions, when they are not the ends of its
            position range (a connection with limits a little wider than the jaws travel).
        settle_ticks: Stop emitting a target once the jaws settle (``SettleDetector``:
            this many readings in a row, taken after its commands, each within
            ``settle_tolerance`` of the one before, after moving or at the target): open,
            closed or on an object. Then the coordinator holds the last command. 0: emit
            until ``hold_duration`` runs out. Meant for a lockstep coordinator, where each
            tick is a new reading and an emitted target steps the robot.
        settle_tolerance: Change between settled readings, as a fraction of travel.
    """

    joint_names: list[str]
    priority: int = 10
    hold_duration: float = 0.0
    open_at: OpenAt = "upper"
    travel: list[tuple[float, float]] | None = None
    settle_ticks: int = 0
    settle_tolerance: float = SETTLE_TOLERANCE


class GripperControlTask(BaseControlTask):
    """Normalized-command owner of a device's gripper joints."""

    def __init__(
        self,
        name: str,
        config: GripperControlTaskConfig,
        limits: list[tuple[float, float]],
    ) -> None:
        if not config.joint_names:
            raise ValueError(f"GripperControlTask '{name}' requires at least one joint")
        if len(limits) != len(config.joint_names):
            raise ValueError(
                f"GripperControlTask '{name}': got {len(limits)} limit pairs for "
                f"{len(config.joint_names)} joints"
            )
        for joint_name, (lo, hi) in zip(config.joint_names, limits, strict=True):
            if not math.isfinite(lo) or not math.isfinite(hi) or lo >= hi:
                raise ValueError(
                    f"GripperControlTask '{name}': joint {joint_name!r} requires "
                    f"finite ordered limits, got ({lo}, {hi})"
                )

        self._name = name
        self._config = config
        self._joint_names = tuple(config.joint_names)
        self._limits = list(limits)
        # Each joint's (closed, open) positions, the ends of the 0.0-1.0 scale.
        self._travel = [
            (hi, lo) if config.open_at == "lower" else (lo, hi) for lo, hi in self._limits
        ]
        if config.travel is not None:
            if len(config.travel) != len(config.joint_names):
                raise ValueError(f"GripperControlTask '{name}': travel needs one pair per joint")
            for (closed, opened), (lo, hi) in zip(config.travel, self._limits, strict=True):
                if closed == opened or not all(lo <= v <= hi for v in (closed, opened)):
                    raise ValueError(
                        f"GripperControlTask '{name}': travel {(closed, opened)} must be two "
                        f"distinct positions within the limits ({lo}, {hi})"
                    )
            self._travel = [(float(closed), float(opened)) for closed, opened in config.travel]
        if config.settle_ticks < 0 or not config.settle_tolerance > 0.0:
            raise ValueError(
                f"GripperControlTask '{name}': settle_ticks must be >= 0 and settle_tolerance > 0"
            )

        self._lock = threading.Lock()
        self._target: list[float] | None = None
        self._target_set_at: float = 0.0
        # Commands without the coordinator clock are stamped on the next tick.
        self._stamp_pending = False
        self._estopped = False
        self._measured: dict[str, float] = {}
        # Settling of the current target, judged on the readings after its first command;
        # None when the task does not settle (settle_ticks 0).
        self._settle: SettleDetector | None = None
        self._commands_sent = 0
        self._settled = False

    def claim(self) -> ResourceClaim:
        """Declare resource requirements."""
        return ResourceClaim(
            joints=frozenset(self._joint_names),
            priority=self._config.priority,
            mode=ControlMode.SERVO_POSITION,
        )

    def is_active(self) -> bool:
        """Always True; compute() decides what to emit so reads stay fresh."""
        return True

    def compute(self, state: CoordinatorState) -> JointCommandOutput | None:
        """Record the measured snapshot, then emit the target while holding."""
        measured = {
            name: pos
            for name in self._joint_names
            if (pos := state.joints.get_position(name)) is not None
        }

        with self._lock:
            if measured:
                self._measured = measured
            if self._estopped or self._target is None:
                return None
            if self._stamp_pending:
                self._target_set_at = state.t_now
                self._stamp_pending = False
            hold = self._config.hold_duration
            if hold > 0.0 and (state.t_now - self._target_set_at) > hold:
                # Hold expired; the coordinator keeps the joint at its last value.
                self._target = None
                self._settled = True
                return None
            if self._has_settled(measured):
                self._target = None
                self._settled = True
                return None
            self._commands_sent += 1
            target = list(self._target)

        return JointCommandOutput(
            joint_names=list(self._joint_names),
            positions=target,
            mode=ControlMode.SERVO_POSITION,
        )

    def _has_settled(self, measured: Mapping[str, float]) -> bool:
        """Feed this tick's reading, taken after a command, to the settle detector."""
        if self._settle is None or self._commands_sent == 0:
            return False
        if any(name not in measured for name in self._joint_names):
            return False
        return self._settle.update(self._fractions([measured[n] for n in self._joint_names]))

    def _fractions(self, positions: Sequence[float]) -> list[float]:
        return [
            (p - closed) / (opened - closed)
            for p, (closed, opened) in zip(positions, self._travel, strict=True)
        ]

    def on_preempted(self, by_task: str, joints: frozenset[str]) -> None:
        """Log preemption; this task is meant to be the sole claimant."""
        claimed = frozenset(self._joint_names)
        if joints & claimed:
            logger.warning(
                "Gripper joints preempted",
                task=self._name,
                preempting_task=by_task,
                joints=sorted(joints & claimed),
            )

    def set_estop(self, estopped: bool) -> None:
        """Latch E-STOP and drop the target so it cannot replay."""
        with self._lock:
            self._estopped = estopped
            if estopped:
                self._target = None

    def set_position(self, values: list[float], t_now: float | None = None) -> bool:
        """Set per-joint targets in the connection's native units."""
        if not self._validate_values("set_position", values, self._limits):
            return False
        return self._latch(list(values), t_now)

    def set_normalized(self, values: list[float], t_now: float | None = None) -> bool:
        """Set per-joint targets as 0.0-1.0 of travel; 0.0 closed, 1.0 open."""
        if not self._validate_values(
            "set_normalized", values, [(_CLOSED, _OPEN)] * len(self._joint_names)
        ):
            return False
        native = [
            closed + (opened - closed) * v
            for v, (closed, opened) in zip(values, self._travel, strict=True)
        ]
        return self._latch(native, t_now)

    def get_position(self) -> list[float] | None:
        """Measured positions in native units, from the tick snapshot."""
        with self._lock:
            if any(n not in self._measured for n in self._joint_names):
                return None
            return [self._measured[n] for n in self._joint_names]

    def get_normalized(self) -> list[float] | None:
        """Measured positions as 0.0-1.0 of travel; 0.0 closed, 1.0 open."""
        positions = self.get_position()
        if positions is None:
            return None
        normalized = self._fractions(positions)
        for name, position, value in zip(self._joint_names, positions, normalized, strict=True):
            if not _CLOSED <= value <= _OPEN:
                logger.warning(
                    "Measured joint is outside declared limits",
                    task=self._name,
                    joint_name=name,
                    value=position,
                    normalized=value,
                )
        return normalized

    def settled(self) -> SettleState | None:
        """Whether the last target is no longer commanded (the jaws settled or the hold ran
        out), and whether the jaws moved meanwhile. None when the task does not settle
        (``settle_ticks`` 0)."""
        if self._config.settle_ticks <= 0:
            return None
        with self._lock:
            moved = self._settle is not None and self._settle.state.moved
            return SettleState(self._settled, moved)

    def get_travel(self) -> dict[str, tuple[float, float]]:
        """Each joint's (closed, open) positions in native units, by joint: the 0.0 and 1.0
        ends of the normalized scale."""
        return dict(zip(self._joint_names, self._travel, strict=True))

    def on_gripper_command(self, msg: Float32, t_now: float) -> bool:
        """Apply one normalized opening to every joint owned by the task."""
        return self.set_normalized([float(msg.data)] * len(self._joint_names), t_now)

    def _validate_values(
        self, method: str, values: list[float], limits: list[tuple[float, float]]
    ) -> bool:
        if len(values) != len(self._joint_names):
            logger.warning(
                "Joint command rejected",
                task=self._name,
                method=method,
                reason="arity",
                expected=len(self._joint_names),
                got=len(values),
            )
            return False
        for name, value, (lo, hi) in zip(self._joint_names, values, limits, strict=True):
            if not math.isfinite(value) or not lo <= value <= hi:
                logger.warning(
                    "Joint command rejected",
                    task=self._name,
                    method=method,
                    joint_name=name,
                    value=value,
                    lower=lo,
                    upper=hi,
                )
                return False
        return True

    def _latch(self, target: list[float], t_now: float | None) -> bool:
        with self._lock:
            if self._estopped:
                return False
            self._target = target
            if self._config.settle_ticks > 0:
                self._settle = SettleDetector(
                    self._fractions(target),
                    samples=self._config.settle_ticks,
                    tolerance=self._config.settle_tolerance,
                )
            self._commands_sent = 0
            self._settled = False
            if t_now is None:
                self._stamp_pending = True
            else:
                self._target_set_at = t_now
                self._stamp_pending = False
        return True


class GripperControlTaskParams(BaseConfig):
    """Task-specific gripper parameters."""

    hold_duration: float = 0.0
    open_at: OpenAt = "upper"
    travel: list[tuple[float, float]] | None = None
    settle_ticks: int = 0
    settle_tolerance: float = SETTLE_TOLERANCE


def _connection_limits(
    cfg: Any, connections: Mapping[str, ConnectionSource]
) -> list[tuple[float, float]]:
    """Read the same per-joint position bounds that the coordinator enforces."""
    where = f"gripper task {cfg.name!r}"
    joint_names = list(cfg.joint_names)
    if not joint_names:
        raise ValueError(f"{where}: requires at least one joint")
    if len(set(joint_names)) != len(joint_names):
        raise ValueError(f"{where}: joint_names must not contain duplicates")
    resolved: list[tuple[float, float]] = []
    for joint_name in joint_names:
        source = connections.get(joint_name.partition("/")[0])
        if source is None:
            raise ValueError(f"{where}: joint {joint_name!r} has no connection source")
        limit = source.position_limit(joint_name)
        if limit.lo is None or limit.hi is None:
            raise ValueError(f"{where}: joint {joint_name!r} has no bounded position range")
        resolved.append((limit.lo, limit.hi))
    return resolved


def create_task(cfg: Any, connections: Mapping[str, ConnectionSource]) -> GripperControlTask:
    params = GripperControlTaskParams.model_validate(cfg.params)
    return GripperControlTask(
        cfg.name,
        GripperControlTaskConfig(
            joint_names=list(cfg.joint_names),
            priority=cfg.priority,
            hold_duration=params.hold_duration,
            open_at=params.open_at,
            travel=params.travel,
            settle_ticks=params.settle_ticks,
            settle_tolerance=params.settle_tolerance,
        ),
        limits=_connection_limits(cfg, connections),
    )
