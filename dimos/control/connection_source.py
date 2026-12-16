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

"""The coordinator's record of one robot it drives through a connection module.

A connection module reports a robot's readings and takes its commands as
standard messages (``JointState``, ``Imu``)
on its ports. The coordinator keeps one ``ConnectionSource`` per robot it
finds among its own ports. It turns each reading into named values with the
shared converters in ``dimos.control.contract.convert``, keeps the latest, and
builds each tick's complete command and the messages that carry it, each
addressed to the kind of port it goes out on.
"""

from __future__ import annotations

from collections.abc import Callable, Collection, Mapping
from dataclasses import dataclass
import math
import threading
import time
from typing import Any

from dimos.control.connection.connection_module import ConnectionConfig
from dimos.control.contract.convert import (
    IMU_INTERFACES,
    JOINT_STATE_FIELDS,
    imu_to_values,
    joint_state_from_values,
    joint_state_to_values,
    motor_command_from_values,
)
from dimos.control.contract.keys import SEPARATOR, Interface, Key
from dimos.control.contract.limits import PD_INTERFACES, Limits, limits as limits_of
from dimos.control.contract.validate import Rejected, validate_command
from dimos.control.task import ControlMode, JointStateSnapshot, MotorCommand, SensorStateSnapshot
from dimos.msgs.sensor_msgs.Imu import Imu
from dimos.msgs.sensor_msgs.JointState import JointState
from dimos.msgs.sensor_msgs.MotorCommandArray import MotorCommandArray
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

Values = dict[str, float]

POSITION_COMMAND = "position_command"
VELOCITY_COMMAND = "velocity_command"
MOTOR_COMMAND = "motor_command"
JOINT_STATE = "joint_state"
IMU = "imu"

#: The kinds of port a coordinator sends a robot commands on, each with the
#: message it carries. A coordinator names such a port ``<robot>_<kind>``.
COMMAND_PORTS: Mapping[str, type] = {
    POSITION_COMMAND: JointState,
    VELOCITY_COMMAND: JointState,
    MOTOR_COMMAND: MotorCommandArray,
}
#: The kinds of port a coordinator reads a robot's readings from, each with
#: the message it carries. Named ``<robot>_<kind>`` too.
READING_PORTS: Mapping[str, type] = {
    JOINT_STATE: JointState,
    IMU: Imu,
}

# Which part of a joint each task control mode drives.
_INTERFACE_BY_MODE: dict[ControlMode, str] = {
    ControlMode.POSITION: Interface.POSITION,
    ControlMode.SERVO_POSITION: Interface.POSITION,
    ControlMode.VELOCITY: Interface.VELOCITY,
    ControlMode.TORQUE: Interface.EFFORT,
}


@dataclass(frozen=True, slots=True)
class PortMessage:
    """One command message and the kind of port it goes out on.

    Attributes:
        port: The port kind, e.g. "velocity_command"; sent on
            ``<robot>_velocity_command``.
        message: The canonical command message to send.
    """

    port: str
    message: Any


@dataclass(frozen=True, slots=True)
class _SensorReading:
    """One number a sensor reports.

    Attributes:
        sensor: The sensor's full name, e.g. "g1/imu".
        reading: What it measures, e.g. "qw".
        key: Its full key, e.g. "g1/imu/qw".
    """

    sensor: str
    reading: str
    key: str


@dataclass(frozen=True, slots=True)
class _Joint:
    """One joint's name, the keys it may report and accept, and its position limit."""

    name: str
    state_keys: dict[str, str]
    command_keys: dict[str, str]
    position_limit: Limits = Limits()


class ConnectionSource:
    """One robot behind a connection module, as the coordinator's tick loop sees it.

    Each tick the robot gets a complete command: what tasks asked for, and
    for every other joint a hold at its last commanded or reported position,
    kept within its limit, or zero velocity if it cannot take a position.
    A robot whose newest
    reading is older than ``reading_timeout_s`` is not commanded, and is
    held where it is once readings return. Does no I/O.

    Args:
        config: The same model and per-joint interfaces supplied to the connection.
        commands: Port kinds it is commanded on, from ``COMMAND_PORTS``.
        readings: Port kinds it is read from, from ``READING_PORTS``.
        reading_timeout_s: How old its newest reading may be, in seconds.
        zero_stiffness_joints: Joints the connection commands with zero
            stiffness, so tasks such as hand guiding may follow them by hand.

    Raises:
        ValueError: If the coordinator cannot drive it: no reading port, a
            motor port without complete PD interfaces, joints that can neither take a velocity nor be held
            at a position they report, or joint ports without a model.
    """

    def __init__(
        self,
        config: ConnectionConfig,
        commands: Collection[str],
        readings: Collection[str],
        reading_timeout_s: float,
        *,
        zero_stiffness_joints: Collection[str] = (),
    ) -> None:
        robot = config.source
        if commands and not readings:
            raise ValueError(f"{robot!r} reports nothing; it needs a reading port")
        self._motor_port = MOTOR_COMMAND in commands
        if self._motor_port and len(commands) != 1:
            raise ValueError(
                "motor_command cannot share a source with separate joint command ports"
            )
        table = limits_of(config)
        self._robot = robot
        self._timeout = reading_timeout_s
        self._limits = table

        self._joint_ports = {
            interface: port
            for interface, port in (
                (Interface.POSITION, POSITION_COMMAND),
                (Interface.VELOCITY, VELOCITY_COMMAND),
            )
            if port in commands
        }

        if self._motor_port:
            self._joint_ports = {interface: MOTOR_COMMAND for interface in PD_INTERFACES}

        keys: dict[str, dict[str, str]] = {}
        for raw_key in table:
            key = Key(raw_key)
            keys.setdefault(key.joint, {})[key.interface] = key
        self._joints = []
        for name, command_keys in keys.items():
            if self._motor_port and set(command_keys) != set(PD_INTERFACES):
                raise ValueError(f"{name}: motor_command requires all five PD interfaces")
            for interface in command_keys:
                if interface not in self._joint_ports:
                    raise ValueError(f"{name}: declared {interface} has no command transport")
            if Interface.VELOCITY not in command_keys and not (
                Interface.POSITION in command_keys and JOINT_STATE in readings
            ):
                raise ValueError(f"{name}: cannot be held; needs velocity or reported position")
            self._joints.append(
                _Joint(
                    name=name,
                    state_keys={i: f"{name}/{i}" for i in JOINT_STATE_FIELDS},
                    command_keys=command_keys,
                    position_limit=table.get(f"{name}/position", Limits()),
                )
            )
        unknown = frozenset(zero_stiffness_joints) - set(keys)
        if unknown:
            raise ValueError(
                f"{robot!r}: zero-stiffness joints are not in its model: {sorted(unknown)}"
            )
        self.zero_stiffness_joints = frozenset(zero_stiffness_joints)
        imu = f"{robot}{SEPARATOR}imu"
        self._sensors = (
            [_SensorReading(imu, i, f"{imu}{SEPARATOR}{i}") for i in IMU_INTERFACES]
            if IMU in readings
            else []
        )

        # Each reading port: how to read its messages, and the keys that show
        # it has reported in full, as groups of which one must be present
        # (for joints, any key of each joint).
        self._readers: dict[str, Callable[[Any], Values]] = {}
        self._needed: dict[str, list[tuple[str, ...]]] = {}
        self._port_keys: dict[str, frozenset[str]] = {}
        for port in readings:
            if port == JOINT_STATE:
                self._readers[port] = _read_joint_state
                groups = [tuple(joint.state_keys.values()) for joint in self._joints]
            elif port == IMU:
                self._readers[port] = _reader(imu_to_values, imu, robot, config.imu_frame)
                groups = [(sensor.key,) for sensor in self._sensors]
            else:
                raise ValueError(
                    f"{robot!r}: {port!r} is not a kind of reading port; "
                    f"one of {', '.join(READING_PORTS)}"
                )
            self._needed[port] = groups
            self._port_keys[port] = frozenset(key for group in groups for key in group)

        # Guards the readings and flags below, which readings change and the
        # tick loop reads.
        self._lock = threading.Lock()
        self._latest: Values = {}
        # The ports whose readings are all in _latest.
        self._reported: frozenset[str] = frozenset()
        # The ports that have ever reported in full.
        self._heard: set[str] = set()
        self._received_at = 0.0
        # When the last reading arrived, by time.monotonic().
        self._port_receipts: dict[str, float] = {}
        self._source_timestamps: dict[str, float] = {}
        # Readings came back after stopping for longer than the timeout, or
        # after drop_holds. The tick loop drops the holds when it sees this.
        self._resumed = False
        # Set by drop_holds: the next reading starts afresh, as after a silence.
        self._restart = False
        # Joint name -> the position it is held at. Only the tick loop touches it.
        self._holds: dict[str, float] = {}
        self._last_warned = float("-inf")

    @property
    def robot(self) -> str:
        """The robot's name, e.g. "arm"."""
        return self._robot

    @property
    def joint_names(self) -> list[str]:
        """Every joint, e.g. ["arm/joint1", "arm/joint2"]."""
        return [joint.name for joint in self._joints]

    @property
    def joint_command_interfaces(self) -> dict[str, frozenset[Interface]]:
        """Declared command interfaces, independent of feedback freshness."""
        return {
            joint.name: frozenset(Interface(key) for key in joint.command_keys)
            for joint in self._joints
        }

    def position_limit(self, joint_name: str) -> Limits:
        """The declared position-command bounds for one fully qualified joint.

        Raises ValueError if the joint does not accept position commands.
        The returned limit is immutable and independent of feedback freshness.
        """
        return self.command_limit(joint_name, Interface.POSITION)

    def command_limit(self, joint_name: str, interface: Interface) -> Limits:
        """The immutable bounds enforced for one declared joint command field.

        Raises ValueError for undeclared joints or interfaces. Reading limits
        neither requires feedback nor changes the connection's command state.
        """
        key = f"{joint_name}/{interface}"
        if key not in self._limits:
            raise ValueError(f"{joint_name!r} has no declared {interface} command")
        return self._limits[key]

    @property
    def command_ports(self) -> list[str]:
        """The kinds of port commands go out on, e.g. ["position_command"]."""
        return list(dict.fromkeys(self._joint_ports.values()))

    @property
    def reading_ports(self) -> list[str]:
        """The kinds of port readings come in on, e.g. ["joint_state"]."""
        return list(self._readers)

    @property
    def reading_timeout_s(self) -> float:
        """How old the newest reading may be, in seconds, before the robot is no longer commanded."""
        return self._timeout

    def on_message(self, port: str, msg: Any) -> bool:
        """Return whether the connection accepted a reading on this port.

        Every message counts: a connection module may send several per tick,
        e.g. one for joints that report effort and one for a gripper that
        does not. Values for other robots, which share a topic with this one,
        are ignored. A message that cannot be read is dropped and logged at
        most once a second; if they keep coming, the robot's readings go
        stale and it is no longer commanded.
        """
        try:
            values = self._readers[port](msg)
            if any(not math.isfinite(value) for value in values.values()):
                raise ValueError("reading contains non-finite values")
        except ValueError as error:
            now = time.monotonic()
            if now - self._last_warned >= 1.0:
                self._last_warned = now
                logger.warning(f"Dropped a {port} message for {self._robot!r}: {error}")
            return False
        mine = {key: value for key, value in values.items() if key in self._port_keys[port]}
        if not mine:
            return False
        now = time.monotonic()
        with self._lock:
            latest, reported = self._latest, self._reported
            if self._restart or any(
                now - receipt > self._timeout for receipt in self._port_receipts.values()
            ):
                # Back after a silence, or holds dropped: wait for a whole new
                # reading, and take the holds again from it.
                latest, reported = {}, frozenset()
                self._port_receipts.clear()
                self._source_timestamps.clear()
                self._resumed = True
                self._restart = False
            # Replaced whole, so the tick loop never sees half of one update.
            latest = {**latest, **mine}
            if port not in reported and all(
                any(key in latest for key in group) for group in self._needed[port]
            ):
                reported = reported | {port}
                self._heard.add(port)
            self._latest, self._reported = latest, reported
            self._port_receipts[port] = now
            self._source_timestamps[port] = msg.ts
            self._received_at = time.time()
        return True

    def drop_holds(self) -> None:
        """Send nothing until the robot reports again, then hold each joint
        where that new reading has it, not where it was last told to be."""
        with self._lock:
            self._reported = frozenset()
            self._restart = True

    def ready_for_control(self, now: float | None = None) -> bool:
        """Whether every required reading port has reported and is fresh.

        Joint ports need a reading for each declared joint; traffic on one
        port cannot refresh another port's cached state.

        Args:
            now: The current ``time.monotonic()``, in seconds. Defaults to now.
        """
        if now is None:
            now = time.monotonic()
        with self._lock:
            return len(self._reported) == len(self._needed) and all(
                now - self._port_receipts[port] <= self._timeout for port in self._needed
            )

    def reading_ages(self) -> dict[str, float]:
        """Seconds since each port's latest accepted reading, on the receiver clock."""
        now = time.monotonic()
        with self._lock:
            return {port: now - received for port, received in self._port_receipts.items()}

    def unreported(self) -> list[str]:
        """The reading ports nothing has ever arrived on, e.g. ["joint_state"]. A
        joint port counts until every joint has reported."""
        with self._lock:
            return [port for port in self._needed if port not in self._heard]

    def read_joints(self) -> JointStateSnapshot:
        """The joints' latest positions, velocities and efforts.

        A joint that does not report something is left out of that lookup,
        rather than given a zero that looks like a real reading.
        """
        with self._lock:
            latest = self._latest
            stamp = self._source_timestamps.get(JOINT_STATE)
            received = self._received_at
        snapshot = JointStateSnapshot(
            timestamp=received,
            joint_command_interfaces=self.joint_command_interfaces,
            source_timestamps={self._robot: stamp} if stamp is not None else {},
        )
        for joint in self._joints:
            for interface, into in (
                (Interface.POSITION, snapshot.joint_positions),
                (Interface.VELOCITY, snapshot.joint_velocities),
                (Interface.EFFORT, snapshot.joint_efforts),
            ):
                key = joint.state_keys.get(interface)
                if key is not None and key in latest:
                    into[joint.name] = latest[key]
        return snapshot

    def read_sensors(self) -> dict[str, dict[str, float]]:
        """Each sensor's latest readings, e.g. ``{"g1/imu": {"qw": 1.0, ...}}``."""
        return self.read_sensor_snapshot().readings

    def read_sensor_snapshot(self) -> SensorStateSnapshot:
        """Read sensor values and their source stamps from the same update."""
        with self._lock:
            latest = self._latest
            stamp = self._source_timestamps.get(IMU)
        readings: dict[str, dict[str, float]] = {}
        for each in self._sensors:
            if each.key in latest:
                readings.setdefault(each.sensor, {})[each.reading] = latest[each.key]
        return SensorStateSnapshot(
            readings, {name: stamp for name in readings} if stamp is not None else {}
        )

    def _motor_values(
        self, winners: Mapping[str, tuple[float | MotorCommand, ControlMode]]
    ) -> Values:
        """Publish the winning command as a unit. A partial set cannot inherit a previous policy's gains."""
        if not winners:
            return {}
        if set(winners) != set(self.joint_names):
            raise ValueError(
                f"{self._robot!r} needs a complete motor command for every declared joint"
            )
        with self._lock:
            latest = self._latest
        values: Values = {}
        for joint in self._joints:
            target, mode = winners[joint.name]
            if mode is not ControlMode.MOTOR_COMMAND or not isinstance(target, MotorCommand):
                raise ValueError(f"{joint.name}: motor port requires MOTOR_COMMAND")
            if target.stiffness is None or target.damping is None:
                raise ValueError(f"{joint.name}: motor port has no configured default gains")
            position = target.position
            if position is None:
                position = latest.get(joint.state_keys[Interface.POSITION])
                if position is None:
                    raise ValueError(f"{joint.name}: no measured position to hold")
            fields = (
                position,
                target.velocity if target.velocity is not None else 0.0,
                target.effort if target.effort is not None else 0.0,
                target.stiffness,
                target.damping,
            )
            for key, number in zip(PD_INTERFACES, fields, strict=True):
                values[joint.command_keys[key]] = number
        return values

    def command(
        self,
        winners: Mapping[str, tuple[float | MotorCommand, ControlMode]],
    ) -> Values:
        """The complete command to send the robot this tick, by key.

        Args:
            winners: Each winning joint's value and control mode, e.g.
                ``{"arm/joint1": (0.3, ControlMode.POSITION)}``. Each interface
                must be authorized by the connection declaration.

        Raises:
            ValueError: If a task drives a joint in a way it does not accept,
                e.g. by velocity when it only takes a position, or a motor target on a position port;
                tells it a position outside its limit; or tells a joint a
                non-finite speed. The robot then gets no command this tick and
                its holds are left as they were.
        """
        if self._motor_port:
            return self._motor_values(winners)
        interfaces = {name: _INTERFACE_BY_MODE.get(mode) for name, (_, mode) in winners.items()}
        # Check every task value first: the connection module refuses the
        # whole message if one is out of range, so no hold may change unless
        # all of them are sendable.
        joints = {joint.name: joint for joint in self._joints}
        for name, (value, _) in winners.items():
            if name not in joints:
                raise ValueError(f"Unknown joint {name}")
            joint = joints[name]
            if isinstance(value, MotorCommand):
                raise ValueError(f"{name}: {self._robot!r} takes no MOTOR_COMMAND output")
            interface = interfaces[name]
            if interface is None or interface not in joint.command_keys:
                raise ValueError(f"{joint.name} cannot be told its {interface}")
            if not math.isfinite(value):
                raise ValueError(f"{name} told {value}, not a finite speed")
            limit = self._limits[joint.command_keys[interface]]
            if not limit.clamp and not _within(value, limit):
                raise ValueError(f"{joint.name} told {value}, outside {limit.lo}..{limit.hi}")
        with self._lock:
            latest = self._latest
            if self._resumed:
                self._holds.clear()
            self._resumed = False
        values: Values = {}
        for joint in self._joints:
            if joint.name in winners:
                interface = interfaces[joint.name]
                assert interface is not None
                value, _ = winners[joint.name]
                assert not isinstance(value, MotorCommand)
                limit = self._limits[joint.command_keys[interface]]
                if limit.clamp:
                    assert limit.lo is not None and limit.hi is not None
                    value = max(limit.lo, min(value, limit.hi))
                values[joint.command_keys[interface]] = value
                if interface == Interface.POSITION:
                    self._holds[joint.name] = value
                else:
                    self._holds.pop(joint.name, None)
                continue
            velocity_key = joint.command_keys.get(Interface.VELOCITY)
            hold = self._hold(joint, latest)
            if hold is not None:
                values[joint.command_keys[Interface.POSITION]] = hold
            elif velocity_key is not None:
                values[velocity_key] = 0.0
        return values

    def command_messages(self, values: Mapping[str, float], ts: float) -> list[PortMessage]:
        """The messages that carry ``values``, each with the kind of port to send it on.

        One per port: a ``JointState`` on each joint port, of the joints told
        that port's kind of value.

        Args:
            values: A command from ``command``.
            ts: When it was made, in Unix seconds.
        """
        if self._motor_port:
            if not values:
                return []
            checked = validate_command(values, self._limits)
            if isinstance(checked, Rejected):
                raise ValueError(checked.detail)
            # Missing gains must fail rather than reuse a previous policy's gains.
            return [
                PortMessage(
                    MOTOR_COMMAND, motor_command_from_values(checked.values, self.joint_names, ts)
                )
            ]
        messages: list[PortMessage] = []
        for interface, port in self._joint_ports.items():
            joints = [
                j.name
                for j in self._joints
                if j.command_keys.get(interface) == f"{j.name}{SEPARATOR}{interface}"
                and j.command_keys[interface] in values
            ]
            if joints:
                messages.append(PortMessage(port, joint_state_from_values(values, joints, ts)))
        return messages

    def _hold(self, joint: _Joint, latest: Values) -> float | None:
        """Where to hold ``joint``, inside its position limit, or ``None`` if
        it cannot be told a position or its position is unknown.

        Args:
            joint: The joint to hold.
            latest: The robot's latest reading, to start a new hold from.
        """
        if Interface.POSITION not in joint.command_keys:
            return None
        held = self._holds.get(joint.name)
        if held is None:
            measured_key = joint.state_keys[Interface.POSITION]
            if measured_key not in latest:
                return None
            held = latest[measured_key]
            self._holds[joint.name] = held
        limit = joint.position_limit
        if limit.lo is not None:
            held = max(held, limit.lo)
        if limit.hi is not None:
            held = min(held, limit.hi)
        return held


def _read_joint_state(msg: Any) -> Values:
    return joint_state_to_values(msg, JOINT_STATE_FIELDS)


def _within(value: float, limit: Limits) -> bool:
    """Whether ``value`` is a finite number inside ``limit``'s bounds."""
    return (
        math.isfinite(value)
        and (limit.lo is None or value >= limit.lo)
        and (limit.hi is None or value <= limit.hi)
    )


def _reader(
    convert: Callable[[Any, Any], Values], part: Any, robot: str, expected_frame: str | None = None
) -> Callable[[Any], Values]:
    """``convert(msg, part)`` for a message in one of this robot's frames.

    Raises:
        ValueError: If the message's frame belongs to another robot: a frame
            with a namespace must start with the robot's name ("go2b/odom");
            one without a namespace ("odom") is taken as this robot's.
    """

    def read(msg: Any) -> Values:
        frame = getattr(msg, "frame_id", "")
        if expected_frame is not None:
            if frame != expected_frame:
                raise ValueError(f"expected IMU frame {expected_frame!r}, got {frame!r}")
        elif SEPARATOR in frame and not frame.startswith(f"{robot}{SEPARATOR}"):
            raise ValueError(f"frame {frame!r} is another robot's")
        return convert(msg, part)

    return read
