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

"""Client for the Deep Robotics M20 basic_server protocol."""

from __future__ import annotations

from collections.abc import Callable
from contextlib import suppress
from datetime import datetime
import json
import socket
from threading import Event, Lock, Thread
import time
from typing import Any, NamedTuple

from dimos.packages.m20.modules.vendor.constants import (
    BASIC_SERVER_BASIC_STATUS_COMMAND,
    BASIC_SERVER_BATTERY_STATUS_COMMAND,
    BASIC_SERVER_CHARGE_COMMAND,
    BASIC_SERVER_CHARGE_TYPE,
    BASIC_SERVER_ERROR_LIST_COMMAND,
    BASIC_SERVER_HEADER,
    BASIC_SERVER_HEARTBEAT_COMMAND,
    BASIC_SERVER_HEARTBEAT_PERIOD_S,
    BASIC_SERVER_HEARTBEAT_TYPE,
    BASIC_SERVER_JSON_ENCODING,
    BASIC_SERVER_LIGHT_COMMAND,
    BASIC_SERVER_MAGIC,
    BASIC_SERVER_MAX_PAYLOAD_BYTES,
    BASIC_SERVER_MODE_COMMAND,
    BASIC_SERVER_MODE_TYPE,
    BASIC_SERVER_REPORT_TYPE,
    CHARGE_ERROR_NAMES,
)
from dimos.utils.logging_config import setup_logger
from dimos.utils.sequential_ids import SequentialIds

logger = setup_logger()


class ChargeReport(NamedTuple):
    status: int
    received_at: float


class ChargeFault(NamedTuple):
    code: int
    # when this code first appeared on the clock
    since: float


class PackReport(NamedTuple):
    voltage: float
    level: float
    temperature: float


class BatteryReport(NamedTuple):
    left: PackReport
    right: PackReport
    received_at: float


class LightReport(NamedTuple):
    front: bool
    back: bool
    received_at: float


class BasicServerLink:
    """Heartbeat, status reports and commands for the M20 basic_server."""

    def __init__(
        self,
        host: str,
        tcp_port: int,
        udp_port: int,
        timeout_s: float,
        read_retry_s: float,
        on_report: Callable[[], None],
        on_battery: Callable[[BatteryReport], None],
        clock: Callable[[], float] = time.monotonic,
    ) -> None:
        self._host = host
        self._tcp_port = tcp_port
        self._udp_port = udp_port
        self._timeout_s = timeout_s
        self._read_retry_s = read_retry_s
        self._on_report = on_report
        self._on_battery = on_battery
        # the monotonic clock that stamps reports, replaceable so tests can drive time
        self._clock = clock
        self._message_ids = SequentialIds()
        self._stop = Event()
        # guards _udp, _peer and _threads against a stop() racing the socket coming up
        self._lock = Lock()
        self._udp: socket.socket | None = None
        self._peer = (host, udp_port)
        self._threads: list[Thread] = []
        self.charge: ChargeReport | None = None
        self.battery: BatteryReport | None = None
        self.lights: LightReport | None = None
        # one record, so a reader never pairs one fault's code with another's time
        self.charge_fault: ChargeFault | None = None
        self.usage_mode: int | None = None

    def start(self) -> None:
        """Start the link; the socket comes up in the background once the robot is reachable."""
        self._stop.clear()
        reader = Thread(target=self._read_reports, name="m20-reports", daemon=True)
        self._threads = [reader]
        reader.start()

    def stop(self) -> None:
        with self._lock:
            self._stop.set()
            udp = self._udp
            threads = list(self._threads)
        if udp is not None:
            # wakes the report reader: shutdown does on Linux, and a datagram to itself (ignored, not from the robot) elsewhere
            with suppress(OSError):
                udp.shutdown(socket.SHUT_RD)
            try:
                udp.sendto(b"", udp.getsockname())
            except OSError as exc:
                logger.warning("M20 basic_server could not wake its report reader: %s", exc)
        for thread in threads:
            thread.join(timeout=self._timeout_s)
        with self._lock:
            udp, self._udp = self._udp, None
        if udp is not None:
            udp.close()

    def _open(self) -> socket.socket | None:
        """Bind the UDP socket, retrying until the robot is reachable; None once stopping."""
        failing = False
        while not self._stop.is_set():
            try:
                peer = (socket.gethostbyname(self._host), self._udp_port)
                # bound to the one interface that reaches the robot, not to every interface
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
                    probe.connect(peer)
                    local_ip = probe.getsockname()[0]
                udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                try:
                    udp.bind((local_ip, 0))
                except OSError:
                    udp.close()
                    raise
            except OSError as exc:
                if not failing:
                    logger.warning("M20 basic_server unreachable, retrying: %s", exc)
                failing = True
                self._stop.wait(self._read_retry_s)
                continue
            with self._lock:
                if self._stop.is_set():
                    udp.close()
                    return None
                self._peer = peer
                self._udp = udp
                heartbeat = Thread(target=self._heartbeat, name="m20-heartbeat", daemon=True)
                self._threads.append(heartbeat)
                heartbeat.start()
            if failing:
                logger.info("M20 basic_server reachable")
            return udp
        return None

    def send_charge(self, command: int) -> bool:
        _message_id, apdu = self._encode(
            BASIC_SERVER_CHARGE_TYPE, BASIC_SERVER_CHARGE_COMMAND, {"Charge": command}
        )
        try:
            self._send(apdu)
        except OSError as exc:
            logger.warning("M20 basic_server charge command failed: %s", exc)
            return False
        return True

    def set_usage_mode(self, mode: int) -> bool:
        return self._checked_request(
            BASIC_SERVER_MODE_TYPE, BASIC_SERVER_MODE_COMMAND, {"Mode": mode}, "usage-mode"
        )

    def set_lights(self, front: bool, back: bool) -> bool:
        items = {"Front": int(front), "Back": int(back)}
        return self._checked_request(
            BASIC_SERVER_MODE_TYPE, BASIC_SERVER_LIGHT_COMMAND, items, "flashlight"
        )

    def _checked_request(
        self, message_type: int, command: int, items: dict[str, Any], name: str
    ) -> bool:
        device = self._request(message_type, command, items)
        if device is None:
            return False
        try:
            error_code = int(device["Items"]["ErrorCode"])
        except (KeyError, TypeError, ValueError):
            logger.error("M20 basic_server returned an invalid %s response", name)
            return False
        if error_code != 0:
            logger.error("M20 basic_server %s switch failed: error %s", name, error_code)
            return False
        return True

    def _request(
        self, message_type: int, command: int, items: dict[str, Any]
    ) -> dict[str, Any] | None:
        message_id, apdu = self._encode(message_type, command, items)
        try:
            with socket.create_connection(
                (self._host, self._tcp_port), timeout=self._timeout_s
            ) as connection:
                connection.sendall(apdu)
                magic, length, response_id, encoding, _reserved = BASIC_SERVER_HEADER.unpack(
                    _recv_exact(connection, BASIC_SERVER_HEADER.size)
                )
                if magic != BASIC_SERVER_MAGIC:
                    raise ValueError("invalid APDU magic")
                if response_id != message_id:
                    raise ValueError("response APDU message ID does not match request")
                if encoding != BASIC_SERVER_JSON_ENCODING:
                    raise ValueError("basic_server response is not JSON")
                payload = _recv_exact(connection, length)
        except (OSError, ValueError) as exc:
            logger.error("M20 basic_server request failed: %s", exc)
            return None
        device = _device(payload)
        if device is None:
            logger.error("M20 basic_server returned an invalid response")
        return device

    def _send(self, apdu: bytes) -> None:
        udp = self._udp
        if udp is None:
            raise OSError("the basic_server link is not running")
        udp.sendto(apdu, (self._host, self._udp_port))

    def _heartbeat(self) -> None:
        failing = False
        while not self._stop.is_set():
            _message_id, apdu = self._encode(
                BASIC_SERVER_HEARTBEAT_TYPE, BASIC_SERVER_HEARTBEAT_COMMAND, {}
            )
            try:
                self._send(apdu)
            except OSError as exc:
                if not failing:
                    logger.warning("M20 basic_server heartbeat failed: %s", exc)
                failing = True
            else:
                if failing:
                    logger.info("M20 basic_server heartbeat recovered")
                failing = False
            self._stop.wait(BASIC_SERVER_HEARTBEAT_PERIOD_S)

    def _read_reports(self) -> None:
        udp = self._open()
        if udp is None:
            return
        while not self._stop.is_set():
            try:
                frame, sender = udp.recvfrom(BASIC_SERVER_MAX_PAYLOAD_BYTES)
            except OSError as exc:
                logger.warning("M20 basic_server read failed: %s", exc)
                self._stop.wait(self._read_retry_s)
                continue
            # The port is open to the robot's whole network, and a report decides whether the robot may move.
            if sender != self._peer:
                continue
            self._handle_report(frame)

    def _handle_report(self, frame: bytes) -> None:
        device = _decode_report(frame)
        if device is None or device.get("Type") != BASIC_SERVER_REPORT_TYPE:
            return
        items = device.get("Items")
        if not isinstance(items, dict):
            return
        command = device.get("Command")
        if command == BASIC_SERVER_BASIC_STATUS_COMMAND:
            basic_status = items.get("BasicStatus")
            if not isinstance(basic_status, dict):
                return
            charge = basic_status.get("Charge")
            usage_mode = basic_status.get("ControlUsageMode")
            if isinstance(charge, int):
                self.charge = ChargeReport(charge, self._clock())
            if isinstance(usage_mode, int):
                self.usage_mode = usage_mode
        elif command == BASIC_SERVER_ERROR_LIST_COMMAND:
            error_list = items.get("ErrorList")
            if not isinstance(error_list, list):
                return
            codes = [
                error.get("errorCode") if isinstance(error, dict) else None for error in error_list
            ]
            # A malformed list can't say an error cleared.
            if not all(isinstance(code, int) for code in codes):
                return
            # The list is every active error, so a charge error no longer listed has cleared.
            charge_errors = [code for code in codes if code in CHARGE_ERROR_NAMES]
            charge_error = charge_errors[-1] if charge_errors else None
            fault = self.charge_fault
            if charge_error is None:
                self.charge_fault = None
            elif fault is None or charge_error != fault.code:
                self.charge_fault = ChargeFault(charge_error, self._clock())
        elif command == BASIC_SERVER_BATTERY_STATUS_COMMAND:
            battery = _battery_report(items.get("BatteryStatus"), self._clock())
            if battery is not None:
                self.battery = battery
                self._on_battery(battery)
            lights = _light_report(items.get("Led"), self._clock())
            if lights is not None:
                self.lights = lights
        else:
            return
        self._on_report()

    def _encode(self, message_type: int, command: int, items: dict[str, Any]) -> tuple[int, bytes]:
        payload = json.dumps(
            {
                "PatrolDevice": {
                    "Type": message_type,
                    "Command": command,
                    "Time": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                    "Items": items,
                }
            },
            separators=(",", ":"),
        ).encode()
        if len(payload) > BASIC_SERVER_MAX_PAYLOAD_BYTES:
            raise ValueError("M20 basic_server payload exceeds the APDU limit")

        message_id = self._message_ids.next() & 0xFFFF
        header = BASIC_SERVER_HEADER.pack(
            BASIC_SERVER_MAGIC, len(payload), message_id, BASIC_SERVER_JSON_ENCODING, b"\0" * 7
        )
        return message_id, header + payload


def _battery_report(status: Any, received_at: float) -> BatteryReport | None:
    if not isinstance(status, dict):
        return None
    packs = [_pack_report(status, side) for side in ("Left", "Right")]
    if packs[0] is None or packs[1] is None:
        return None
    return BatteryReport(packs[0], packs[1], received_at)


def _light_report(led: Any, received_at: float) -> LightReport | None:
    fill = led.get("Fill") if isinstance(led, dict) else None
    if not isinstance(fill, dict):
        return None
    front, back = fill.get("Front"), fill.get("Back")
    if front not in (0, 1) or back not in (0, 1):
        return None
    return LightReport(bool(front), bool(back), received_at)


def _pack_report(status: dict[str, Any], side: str) -> PackReport | None:
    voltage = _number(status.get(f"Voltage{side}"))
    level = _number(status.get(f"BatteryLevel{side}"))
    temperature = _number(status.get(f"battery_temperature{side}"))
    if voltage is None or level is None or temperature is None:
        return None
    return PackReport(voltage, level, temperature)


def _number(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    return float(value)


def _decode_report(frame: bytes) -> dict[str, Any] | None:
    if len(frame) < BASIC_SERVER_HEADER.size or not frame.startswith(BASIC_SERVER_MAGIC):
        return None
    return _device(frame[BASIC_SERVER_HEADER.size :])


def _device(payload: bytes) -> dict[str, Any] | None:
    try:
        decoded = json.loads(payload)
    except (ValueError, RecursionError):
        return None
    device = decoded.get("PatrolDevice") if isinstance(decoded, dict) else None
    return device if isinstance(device, dict) else None


def _recv_exact(connection: socket.socket, size: int) -> bytes:
    result = bytearray()
    while len(result) < size:
        chunk = connection.recv(size - len(result))
        if not chunk:
            raise OSError("basic_server closed the connection before completing its response")
        result.extend(chunk)
    return bytes(result)
