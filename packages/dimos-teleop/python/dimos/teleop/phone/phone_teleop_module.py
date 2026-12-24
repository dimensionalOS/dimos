#!/usr/bin/env python3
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

"""
Phone Teleoperation Module.

Receives raw sensor data (TwistStamped) and button state (Bool) from the
phone web app via an embedded FastAPI WebSocket server.  Computes orientation
deltas from an initial orientation captured on engage, converts to TwistStamped
velocity commands via configurable gains, and publishes.
"""

from dataclasses import dataclass
from pathlib import Path
import threading
import time
from typing import Any

from fastapi import WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse
from fastapi.staticfiles import StaticFiles
from pydantic import Field

from dimos.constants import WRITE_ROOT
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import Out
from dimos.msgs.geometry_msgs.Twist import Twist
from dimos.msgs.geometry_msgs.TwistStamped import TwistStamped
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.raw.geometry_msgs.TwistStamped import TwistStamped as LCMTwistStamped
from dimos.msgs.raw.std_msgs.Bool import Bool as LCMBool
from dimos.msgs.std_msgs.Bool import Bool
from dimos.protocol.pubsub.impl.zenohpubsub import raise_on_publish_error
from dimos.teleop.utils.web_server import TeleopWebServer
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

STATIC_DIR = Path(__file__).parent / "web" / "static"


@dataclass
class _PhoneInput:
    """The last sensor sample from one WebSocket."""

    sensors: TwistStamped | None = None
    received_at: float = 0.0
    held: bool = False

    def is_fresh(self, timeout: float) -> bool:
        return self.sensors is not None and time.monotonic() - self.received_at <= timeout


class PhoneTeleopConfig(ModuleConfig):
    control_loop_hz: float = 50.0
    linear_gain: float = 1.0 / 30.0  # Gain: maps degrees of tilt to m/s. 30 deg -> 1.0 m/s
    angular_gain: float = 1.0 / 30.0  # Gain: maps gyro deg/s to rad/s. 30 deg/s -> 1.0 rad/s
    server_port: int = 8444
    # The phone sends at 50 Hz. Input older than this stops the robot.
    input_timeout_s: float = Field(default=0.5, gt=0)


class PhoneTeleopModule(Module):
    """
    Receives raw sensor data from the phone web app via an embedded WebSocket server:
      - TwistStamped: linear=(roll, pitch, yaw) deg, angular=(gyro) deg/s
      - Bool: teleop button state (True = held)

    Outputs:
        - twist_output: TwistStamped (velocity command for robot)
    """

    config: PhoneTeleopConfig
    _uses_gyro = True

    # Output: velocity command to robot
    twist_output: Out[TwistStamped]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)

        self._is_engaged: bool = False
        self._stops_remaining = 0
        self._driver: _PhoneInput | None = None
        self._initial_sensors: TwistStamped | None = None
        self._lock = threading.RLock()

        # Control loop
        self._control_loop_thread: threading.Thread | None = None
        self._stop_event = threading.Event()
        self._stop_thread: threading.Thread | None = None
        self._drive_sample_at = 0.0
        self._last_control_tick = 0.0

        # Embedded web server — TeleopWebServer provides FastAPI app + run()/shutdown()
        self._web_server = TeleopWebServer(port=self.config.server_port)
        self._web_server_thread: threading.Thread | None = None

        # Fingerprint-based message dispatch table
        self._decoders: dict[bytes, Any] = {
            LCMTwistStamped._get_packed_fingerprint(): self._on_sensors_bytes,
            LCMBool._get_packed_fingerprint(): self._on_button_bytes,
        }

        self._setup_routes()

    def _setup_routes(self) -> None:
        """Register teleop routes on the embedded web server."""

        @self._web_server.app.get("/teleop", response_class=HTMLResponse)
        @self._web_server.app.get("/static/index.html", response_class=HTMLResponse)
        async def teleop_index() -> HTMLResponse:
            index_path = STATIC_DIR / "index.html"
            gyro = "on" if self._uses_gyro else "off"
            page = index_path.read_text().replace("{{gyro}}", gyro)
            timeout_ms = str(self.config.input_timeout_s * 1000)
            return HTMLResponse(content=page.replace("{{timeout_ms}}", timeout_ms))

        if STATIC_DIR.is_dir():
            self._web_server.app.mount(
                "/static", StaticFiles(directory=str(STATIC_DIR)), name="teleop_static"
            )

        @self._web_server.app.websocket("/ws")
        async def websocket_endpoint(ws: WebSocket) -> None:
            await ws.accept()
            phone = _PhoneInput()
            logger.info("Phone client connected")
            try:
                while True:
                    data = await ws.receive_bytes()
                    fingerprint = data[:8]
                    decoder = self._decoders.get(fingerprint)
                    if decoder:
                        decoder(phone, data)
                    else:
                        logger.warning(f"Unknown message fingerprint: {fingerprint.hex()}")
            except WebSocketDisconnect:
                logger.info("Phone client disconnected")
            except Exception:
                logger.exception("WebSocket error")
            finally:
                with self._lock:
                    if self._driver is phone:
                        self._drop_input("the phone disconnected")

    @rpc
    def start(self) -> None:
        super().start()
        self._start_server()
        self._start_control_loop()

    @rpc
    def stop(self) -> None:
        self._stop_control_loop()
        self._stop_server()
        super().stop()

    def _engage(self) -> bool:
        """Engage using the neutral orientation from the button press."""
        if self._driver is None or self._initial_sensors is None:
            logger.error("Engage failed: no sensor data yet")
            return False
        self._is_engaged = True
        logger.info("Phone teleop engaged")
        return True

    def _disengage(self) -> None:
        """Disengage: stop publishing"""
        self._is_engaged = False
        logger.info("Phone teleop disengaged")

    def _drop_input(self, reason: str | None = None) -> None:
        """Forget what the phone sent and stop the robot. Assumes self._lock is held.

        The held button would otherwise keep its last value, and the control loop
        would keep publishing the last twist.
        """
        self._driver = None
        self._initial_sensors = None
        if self._is_engaged:
            if reason:
                logger.warning("Phone teleop stops the robot", reason=reason)
            self._disengage()
            # A congested Zenoh publisher can silently drop a zero. Repeat it
            # on the next tick before another button press can drive.
            self._stops_remaining = 2

    def _stop_tick(self) -> None:
        with self._lock:
            self._expire_input()
            if not self._stops_remaining:
                return
        try:
            with raise_on_publish_error():
                self._publish_msg(TwistStamped(frame_id="phone"))
        except Exception:
            logger.exception("Could not stop phone teleop, retrying on the next control tick")
        else:
            with self._lock:
                self._stops_remaining -= 1

    def _drive_cancelled(self) -> bool:
        with self._lock:
            return (
                self._stop_event.is_set()
                or not self._is_engaged
                or time.monotonic() - self._drive_sample_at > self.config.input_timeout_s
            )

    def _expire_input(self) -> None:
        if self._driver is not None and not self._driver.is_fresh(self.config.input_timeout_s):
            self._drop_input(f"no input for {self.config.input_timeout_s} s")
        # A newer sample may have arrived just before the previous one expired.
        # Measure a stalled controller separately from the age of its input.
        elif (
            self._is_engaged
            and time.monotonic() - self._last_control_tick > self.config.input_timeout_s
        ):
            self._drop_input("the control loop stalled")

    def _on_sensors_bytes(self, phone: _PhoneInput, data: bytes) -> None:
        """Decode raw LCM bytes into TwistStamped and update sensor state."""
        received_at = time.monotonic()
        msg = TwistStamped.lcm_decode(data)
        with self._lock:
            # A resumed sample can arrive between control ticks.
            self._expire_input()
            # Use local time for the timeout. The phone's clock only identifies new samples.
            if phone.sensors is None or msg.ts != phone.sensors.ts:
                phone.sensors = msg
                phone.received_at = received_at

    def _on_button_bytes(self, phone: _PhoneInput, data: bytes) -> None:
        """Only the phone holding the button controls the robot."""
        held = Bool.lcm_decode(data).data
        with self._lock:
            # After a timeout, the same held button must not set a new neutral tilt.
            if held == phone.held:
                return
            if held and self._driver is None:
                # A delayed first press can try again with the next fresh pair.
                if not phone.is_fresh(self.config.input_timeout_s):
                    return
                self._driver = phone
                # A pending stop can delay the first control tick past the next tilt.
                self._initial_sensors = phone.sensors
            elif not held and self._driver is phone:
                self._drop_input()
            phone.held = held

    def _start_server(self) -> None:
        """Start the embedded FastAPI server with HTTPS in a daemon thread."""
        if self._web_server_thread is not None and self._web_server_thread.is_alive():
            logger.warning("Web server already running")
            return

        self._web_server_thread = threading.Thread(
            target=self._web_server.run,
            kwargs={"ssl": True, "ssl_certs_dir": WRITE_ROOT / "assets" / "teleop_certs"},
            daemon=True,
            name="PhoneTeleopWebServer",
        )
        self._web_server_thread.start()
        for url in self._web_server.get_urls("/teleop", ssl=True):
            logger.info("Phone teleop web server started", url=url)

    def _stop_server(self) -> None:
        """Shutdown the embedded web server."""
        self._web_server.shutdown()
        if self._web_server_thread is not None:
            self._web_server_thread.join(timeout=3)
            self._web_server_thread = None
        logger.info("Phone teleop web server stopped")

    def _start_control_loop(self) -> None:
        if self._control_loop_thread is not None and self._control_loop_thread.is_alive():
            return

        self._stop_event.clear()
        self._control_loop_thread = threading.Thread(
            target=self._control_loop,
            daemon=True,
            name="PhoneTeleopControlLoop",
        )
        self._stop_thread = threading.Thread(
            target=self._stop_loop, daemon=True, name="PhoneTeleopStop"
        )
        self._stop_thread.start()
        self._control_loop_thread.start()
        logger.info(f"Control loop started at {self.config.control_loop_hz} Hz")

    def _stop_control_loop(self) -> None:
        with self._lock:
            self._drop_input()
            self._stop_event.set()
        if self._stop_thread is not None:
            self._stop_thread.join(timeout=1.0)
            self._stop_thread = None
        if self._control_loop_thread is not None:
            self._control_loop_thread.join(timeout=1.0)
            self._control_loop_thread = None
        logger.info("Control loop stopped")

    def _control_loop(self) -> None:
        period = 1.0 / self.config.control_loop_hz

        while not self._stop_event.is_set():
            loop_start = time.perf_counter()
            self._control_tick()

            elapsed = time.perf_counter() - loop_start
            sleep_time = period - elapsed
            if sleep_time > 0:
                self._stop_event.wait(sleep_time)

    def _stop_loop(self) -> None:
        # A drive can block in an encoder or a subscriber. Neither publication
        # belongs on the WebSocket thread or under the input lock.
        period = min(1.0 / self.config.control_loop_hz, 0.05)
        while not self._stop_event.wait(period):
            self._stop_tick()

        # Leave room for one transient failure when shutdown initiates the stop.
        for _ in range(3):
            if not self._stops_remaining:
                break
            self._stop_tick()
            if self._stops_remaining:
                time.sleep(period)

    def _control_tick(self) -> None:
        with self._lock:
            self._expire_input()
            if self._stops_remaining or self._stop_event.is_set():
                return
            self._handle_engage()
            if not self._is_engaged or self._driver is None:
                return
            self._last_control_tick = time.monotonic()
            self._drive_sample_at = self._driver.received_at
            output_twist = self._get_output_twist()
        if output_twist is not None:
            try:
                with raise_on_publish_error():
                    self._publish_msg(output_twist)
            except Exception:
                logger.exception("Failed to publish phone velocity")
                with self._lock:
                    if self._is_engaged:
                        self._drop_input("velocity publication failed")

    def _handle_engage(self) -> None:
        """
        Override to customize engagement logic.
        Default: button hold = engaged, release = disengaged.
        """
        if self._driver is not None and not self._is_engaged:
            self._engage()

    def _get_output_twist(self) -> TwistStamped | None:
        """Compute twist from orientation delta.
        Override to customize twist computation (e.g., apply scaling, filtering).
        Default: Computes delta angles from initial orientation, applies gains.
        """
        current = self._driver.sensors if self._driver is not None else None
        initial = self._initial_sensors
        if current is None or initial is None:
            return None

        delta: Twist = Twist(current) - Twist(initial)

        # Handle yaw wraparound (linear.z = yaw, 0-360 degrees)
        d_yaw = delta.linear.z
        if d_yaw > 180:
            d_yaw -= 360
        elif d_yaw < -180:
            d_yaw += 360

        cfg = self.config
        return TwistStamped(
            ts=current.ts,
            frame_id="phone",
            linear=Vector3(
                x=-delta.linear.y * cfg.linear_gain,  # pitch forward -> drive forward
                y=-delta.linear.x * cfg.linear_gain,  # roll right -> strafe right
                z=d_yaw * cfg.linear_gain,  # yaw delta
            ),
            angular=Vector3(
                x=current.angular.x * cfg.angular_gain,
                y=current.angular.y * cfg.angular_gain,
                z=current.angular.z * cfg.angular_gain,
            ),
        )

    def _publish_msg(self, output_msg: TwistStamped) -> None:
        """
        Override to customize output (e.g., apply limits, remap axes).
        """
        self.twist_output.publish(
            output_msg, cancelled=lambda: not output_msg.is_zero() and self._drive_cancelled()
        )
