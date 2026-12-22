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
WebXR Teleoperation Module.

Receives spatial input tracking data from the WebXR client via an embedded
FastAPI WebSocket server.  Transforms from WebXR to robot frame, computes
deltas, and publishes PoseStamped commands.
"""

import asyncio
from dataclasses import dataclass
import json
import logging
import math
from pathlib import Path
import threading
import time
from typing import Any, TypeVar

from fastapi import WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse
from fastapi.staticfiles import StaticFiles
from pydantic import Field, ValidationError
from reactivex.disposable import Disposable

from dimos.constants import WRITE_ROOT
from dimos.core.core import rpc
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.imitation.collection.episode import EpisodeStatus
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.raw.geometry_msgs.PoseStamped import PoseStamped as LCMPoseStamped
from dimos.msgs.raw.sensor_msgs.Joy import Joy as LCMJoy
from dimos.msgs.sensor_msgs.Joy import Joy
from dimos.msgs.std_msgs.String import String
from dimos.teleop.utils.teleop_transforms import webxr_to_robot
from dimos.teleop.utils.web_server import TeleopWebServer
from dimos.teleop.webxr.body_tracking import BodyTrackingMode, BodyTrackingSnapshot

# Hand is re-exported for callers; it lives in controller_types.
from dimos.teleop.webxr.controller_types import Buttons, Hand, WebXRControllerState
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

STATIC_DIR = Path(__file__).parent / "web" / "static"
BUTTON_DEBOUNCE_S = 0.05


async def _ws_send_text(ws: WebSocket, data: str) -> None:
    try:
        await ws.send_text(data)
    except Exception:
        # The receive loop removes disconnected clients. Outbound status
        # updates should not disrupt teleoperation while that happens.
        pass


@dataclass
class WebXRTeleopStatus:
    """Current teleoperation status."""

    left_engaged: bool
    right_engaged: bool
    left_pose: PoseStamped | None
    right_pose: PoseStamped | None
    buttons: Buttons


class WebXRTeleopConfig(ModuleConfig):
    """Configuration for WebXR Teleoperation Module."""

    control_loop_hz: float = 50.0
    server_port: int = 8443
    input_timeout_s: float = Field(default=1.0, gt=0)
    body_tracking_mode: BodyTrackingMode = "off"
    # Quest button (e.g. "B") whose press moves ArmTeleopModule's arms to the zero joint pose.
    zero_button: str | None = None


_Config = TypeVar("_Config", bound=WebXRTeleopConfig)


class WebXRTeleopModule(Module):
    """Teleoperation module for browser WebXR input sources.

    Receives controller data from the WebXR client via an embedded WebSocket
    server, computes output poses, and publishes them.  Subclass to customize
    pose computation, output format, and engage behavior.

    Inputs:
        - webxr_pose, webxr_joy: the same controller poses and buttons the browser
          sends over the WebSocket, for a page that publishes them on topics instead

    Outputs:
        - left_controller_output: PoseStamped (output pose for left hand)
        - right_controller_output: PoseStamped (output pose for right hand)
        - teleop_buttons: Buttons (button states for both controllers)
        - body_tracking: named body-joint poses in their WebXR reference space
    """

    config: WebXRTeleopConfig

    # Outputs: delta poses for each controller
    left_controller_output: Out[PoseStamped]
    right_controller_output: Out[PoseStamped]
    teleop_buttons: Out[Buttons]
    button_pressed: Out[Buttons]
    button_released: Out[Buttons]
    status: In[String]
    webxr_pose: In[PoseStamped]
    webxr_joy: In[Joy]
    webxr_body: In[String]
    body_tracking: Out[BodyTrackingSnapshot]

    def __init__(self, **kwargs: Any) -> None:
        super().__init__(**kwargs)

        # Engage state (per-hand)
        self._is_engaged: dict[Hand, bool] = {Hand.LEFT: False, Hand.RIGHT: False}
        self._initial_poses: dict[Hand, PoseStamped | None] = {Hand.LEFT: None, Hand.RIGHT: None}
        self._current_poses: dict[Hand, PoseStamped | None] = {Hand.LEFT: None, Hand.RIGHT: None}
        self._controllers: dict[Hand, WebXRControllerState | None] = {
            Hand.LEFT: None,
            Hand.RIGHT: None,
        }
        self._last_pose_update: dict[Hand, float | None] = {Hand.LEFT: None, Hand.RIGHT: None}
        self._last_controller_update: dict[Hand, float | None] = {
            Hand.LEFT: None,
            Hand.RIGHT: None,
        }
        self._lock = threading.RLock()
        self._translation_scale = 1.0

        # Control loop
        self._control_loop_thread: threading.Thread | None = None
        self._stop_event = threading.Event()

        # Embedded web server, initialized during the module start lifecycle.
        self._web_server: TeleopWebServer | None = None
        self._web_server_thread: threading.Thread | None = None

        # Fingerprint-based message dispatch table
        self._decoders: dict[bytes, Any] = {
            LCMPoseStamped._get_packed_fingerprint(): self._on_pose_bytes,
            LCMJoy._get_packed_fingerprint(): self._on_joy_bytes,
        }

        # Tracked here so subclasses can push from non-asyncio threads.
        # _clients_lock guards add/discard/snapshot of the set across the
        # uvicorn thread and the RX subscriber thread.
        self._connected_clients: set[WebSocket] = set()
        self._multi_cam_clients: set[WebSocket] = set()
        self._video_busy: set[tuple[WebSocket, int]] = set()
        self._clients_lock = threading.Lock()
        self._ws_loop: asyncio.AbstractEventLoop | None = None
        self._latest_episode_status: EpisodeStatus | None = None
        self._latest_teleop_status_json: str | None = None
        self._body_report_started_at: float | None = None
        self._body_snapshots_since_report = 0
        self._body_tracking_acquired = False
        self._debounced_buttons = 0
        self._button_candidates: dict[int, tuple[bool, float]] = {}
        self._input_source: str | None = None
        self._warned_two_sources = False

    def _setup_routes(self) -> None:
        """Register teleop routes on the embedded web server."""
        assert self._web_server is not None

        @self._web_server.app.get("/teleop", response_class=HTMLResponse)
        async def teleop_index() -> HTMLResponse:
            index_path = STATIC_DIR / "index.html"
            return HTMLResponse(content=index_path.read_text())

        @self._web_server.app.get("/teleop/config")
        async def teleop_config() -> dict[str, Any]:
            return self._webxr_client_config()

        if STATIC_DIR.is_dir():
            self._web_server.app.mount(
                "/static", StaticFiles(directory=str(STATIC_DIR)), name="teleop_static"
            )

        @self._web_server.app.websocket("/ws")
        async def websocket_endpoint(ws: WebSocket) -> None:
            await ws.accept()
            self._ws_loop = asyncio.get_running_loop()
            if not self._client_connected(ws):
                logger.warning("Rejecting additional WebXR control client")
                await ws.close(code=1008, reason="A WebXR control client is already connected")
                return
            logger.info("WebXR client connected")
            try:
                while True:
                    message = await ws.receive()
                    if message["type"] == "websocket.disconnect":
                        logger.info("WebXR client disconnected")
                        break
                    data = message.get("bytes")
                    text = message.get("text")
                    if data is not None:
                        self._note_input_source("websocket")
                        self._dispatch_binary_message(data)
                    elif text is not None:
                        if not self._handle_client_control_text(ws, text):
                            self._dispatch_text_message(text)
            except WebSocketDisconnect:
                logger.info("WebXR client disconnected")
            except Exception:
                logger.exception("WebSocket error")
            finally:
                self._client_disconnected(ws)

    def _webxr_client_config(self) -> dict[str, Any]:
        required_features = ["local-floor"]
        optional_features = ["hand-tracking"]
        session_modes = ["immersive-ar", "immersive-vr"]

        if self.config.body_tracking_mode != "off":
            optional_features.append("bounded-floor")
        if self.config.body_tracking_mode == "optional":
            optional_features.append("body-tracking")
        elif self.config.body_tracking_mode == "required":
            required_features.append("body-tracking")
            session_modes = ["immersive-ar"]

        return {
            "body_tracking_mode": self.config.body_tracking_mode,
            "session_modes": session_modes,
            "session_options": {
                "requiredFeatures": required_features,
                "optionalFeatures": optional_features,
            },
        }

    def _dispatch_binary_message(self, data: bytes) -> bool:
        fingerprint = data[:8]
        decoder = self._decoders.get(fingerprint)
        if decoder is None:
            logger.warning("Unknown WebXR message fingerprint", fingerprint=fingerprint.hex())
            return False
        decoder(data)
        return True

    def _on_control_action(self, action: str) -> None:
        """Override in subclasses to forward explicit UI control actions (never controller buttons)."""

    def _handle_client_control_text(self, ws: WebSocket, payload: str) -> bool:
        try:
            parsed = json.loads(payload)
        except ValueError:
            return False
        if not isinstance(parsed, dict):
            return False
        msg_type = parsed.get("type")
        if msg_type == "client_hello":
            if bool(parsed.get("multi_cam")):
                with self._clients_lock:
                    self._multi_cam_clients.add(ws)
                logger.info("WebXR native multi-cam client registered")
            self._on_control_action("status")
            return True
        if msg_type == "control_action":
            action = parsed.get("action")
            if isinstance(action, str) and action in {
                "activate",
                "arm_dry_run",
                "disarm",
                "stop_motion",
                "estop",
                "status",
            }:
                self._on_control_action(action)
                return True
        return False

    def _dispatch_text_message(self, payload: str) -> bool:
        try:
            snapshot = BodyTrackingSnapshot.model_validate_json(payload)
        except ValidationError as exc:
            logger.warning("Dropping malformed WebXR body snapshot", error=str(exc))
            return False
        self.body_tracking.publish(snapshot)
        self._log_body_tracking(snapshot)
        return True

    def _on_body_stream(self, message: String) -> None:
        """Use the same optional body snapshot protocol over topics and WebSocket."""
        self._note_input_source("stream")
        self._dispatch_text_message(message.data)

    def _on_stream_message(self, msg: PoseStamped | Joy) -> None:
        """Take one controller pose or button message from webxr_pose / webxr_joy.

        It goes through the same handlers as the same message sent over the WebSocket.
        """
        self._note_input_source("stream")
        try:
            if isinstance(msg, Joy):
                self._on_joy(msg)
            else:
                self._on_pose(msg)
        except ValueError as exc:
            logger.warning("Dropping WebXR stream message", error=str(exc))

    def _note_input_source(self, source: str) -> None:
        """Warn once when controller input comes from both the WebSocket and the streams."""
        if self._input_source not in (None, source) and not self._warned_two_sources:
            self._warned_two_sources = True
            logger.warning(
                "WebXR input arrives over both /ws and webxr_pose/webxr_joy; the newest message wins"
            )
        self._input_source = source

    def _log_body_tracking(self, snapshot: BodyTrackingSnapshot) -> None:
        joints = snapshot.joints
        if joints and not self._body_tracking_acquired:
            self._body_tracking_acquired = True
            logger.info(
                "WebXR body tracking acquired",
                reference_space=snapshot.frame_id,
                resolved_joint_count=len(joints),
            )

        if not logger.isEnabledFor(logging.DEBUG):
            return
        now = time.monotonic()
        if self._body_report_started_at is None:
            self._body_report_started_at = now
            return
        self._body_snapshots_since_report += 1
        elapsed = now - self._body_report_started_at
        if elapsed < 5.0:
            return
        logger.debug(
            "WebXR body tracking health",
            snapshot_rate_hz=round(self._body_snapshots_since_report / elapsed, 1),
            state="unavailable" if joints is None else "empty" if not joints else "tracking",
            reference_space=snapshot.frame_id,
            resolved_joint_count=len(joints) if joints else 0,
            joint_positions={
                name: tuple(round(value, 3) for value in pose.position)
                for name, pose in (joints or {}).items()
            },
        )
        self._body_report_started_at = now
        self._body_snapshots_since_report = 0

    def _client_connected(self, ws: WebSocket) -> bool:
        with self._clients_lock:
            if self._connected_clients:
                return False
            self._connected_clients.add(ws)
            self._reset_controller_state()
        with self._lock:
            status = self._latest_episode_status
            teleop_status_json = self._latest_teleop_status_json
        if status is not None:
            self._broadcast_text(self._encode_episode_status(status))
        if teleop_status_json is not None:
            self._broadcast_text(teleop_status_json)
        return True

    def _client_disconnected(self, ws: WebSocket) -> None:
        with self._clients_lock:
            was_connected = ws in self._connected_clients
            self._connected_clients.discard(ws)
            self._multi_cam_clients.discard(ws)
            self._video_busy = {entry for entry in self._video_busy if entry[0] is not ws}
            if was_connected:
                self._reset_controller_state()

    def _broadcast_text(self, data: str) -> None:
        """Schedule a text message for the active WebXR client."""
        loop = self._ws_loop
        if loop is None:
            return
        with self._clients_lock:
            clients = tuple(self._connected_clients)
        for ws in clients:
            asyncio.run_coroutine_threadsafe(_ws_send_text(ws, data), loop)

    def _on_episode_status(self, message: String) -> None:
        try:
            status = EpisodeStatus.from_json(message.data)
        except ValueError:
            logger.warning("Ignoring invalid episode status JSON", exc_info=True)
            return
        with self._lock:
            self._latest_episode_status = status
        self._broadcast_text(self._encode_episode_status(status))

    @staticmethod
    def _encode_episode_status(status: EpisodeStatus) -> str:
        payload = status.model_dump(mode="json")
        payload["type"] = "episode_status"
        payload["elapsed_s"] = (
            max(0.0, time.time() - status.ts) if status.state == "recording" else 0.0
        )
        return json.dumps(payload, separators=(",", ":"))

    @rpc
    def build(self) -> None:
        super().build()
        if self.status.connection is not None or self.status._transport is not None:
            self.register_disposable(Disposable(self.status.subscribe(self._on_episode_status)))
        # Plain subscribe, not handle_*: those keep only the newest message, which
        # would drop one hand when both hands' messages arrive back to back.
        streams: tuple[In[Any], ...] = (self.webxr_pose, self.webxr_joy)
        for stream in streams:
            if stream.connection is not None or stream._transport is not None:
                self.register_disposable(Disposable(stream.subscribe(self._on_stream_message)))
        if self.webxr_body.connection is not None or self.webxr_body._transport is not None:
            self.register_disposable(Disposable(self.webxr_body.subscribe(self._on_body_stream)))

    @rpc
    def start(self) -> None:
        super().start()
        self._body_report_started_at = None
        self._body_snapshots_since_report = 0
        self._body_tracking_acquired = False
        self._web_server = TeleopWebServer(host="0.0.0.0", port=self.config.server_port)
        self._setup_routes()
        self._start_server()
        self._start_control_loop()
        logger.info("WebXR Teleoperation Module started")

    @rpc
    def stop(self) -> None:
        self._stop_control_loop()
        self._reset_controller_state()
        self._stop_server()
        super().stop()

    def _reset_controller_state(self) -> None:
        """Clear stale input and immediately release every debounced button."""
        with self._lock:
            for hand in Hand:
                self._is_engaged[hand] = False
                self._initial_poses[hand] = None
                self._current_poses[hand] = None
                self._controllers[hand] = None
                self._last_pose_update[hand] = None
                self._last_controller_update[hand] = None
            self._publish_button_state(None, None)
            self._release_all_buttons()
            self._publish_safe_command()

    def _expire_stale_state(self, now: float) -> None:
        """Disengage hands whose pose or controller updates have timed out.

        Assumes ``self._lock`` is held.
        """
        input_expired = False
        for hand in Hand:
            pose_update = self._last_pose_update[hand]
            controller_update = self._last_controller_update[hand]
            pose_stale = pose_update is None or now - pose_update > self.config.input_timeout_s
            controller_stale = (
                controller_update is None or now - controller_update > self.config.input_timeout_s
            )
            input_expired |= (pose_stale and pose_update is not None) or (
                controller_stale and controller_update is not None
            )
            if pose_stale:
                self._current_poses[hand] = None
                self._last_pose_update[hand] = None
            if controller_stale:
                self._controllers[hand] = None
                self._last_controller_update[hand] = None
            if pose_stale or controller_stale:
                self._is_engaged[hand] = False
                self._initial_poses[hand] = None
        if input_expired:
            self._publish_safe_command()

    def _publish_safe_command(self) -> None:
        """Publish any subclass-specific command needed to stop motion."""

    def _engage(self, hand: Hand | None = None) -> bool:
        """Engage a hand. Assumes self._lock is held."""
        hands = [hand] if hand is not None else list(Hand)
        for h in hands:
            pose = self._current_poses.get(h)
            if pose is None:
                logger.error(f"Engage failed: {h.name.lower()} controller has no data")
                return False
            self._initial_poses[h] = pose
            self._is_engaged[h] = True
            logger.info(f"{h.name} engaged.")
        return True

    def _disengage(self, hand: Hand | None = None) -> None:
        """Disengage a hand. Assumes self._lock is held."""
        hands = [hand] if hand is not None else list(Hand)
        for h in hands:
            self._is_engaged[h] = False
            logger.info(f"{h.name} disengaged.")

    def get_status(self) -> WebXRTeleopStatus:
        with self._lock:
            left = self._controllers.get(Hand.LEFT)
            right = self._controllers.get(Hand.RIGHT)
            return WebXRTeleopStatus(
                left_engaged=self._is_engaged[Hand.LEFT],
                right_engaged=self._is_engaged[Hand.RIGHT],
                left_pose=self._current_poses.get(Hand.LEFT),
                right_pose=self._current_poses.get(Hand.RIGHT),
                buttons=Buttons.from_controllers(left, right),
            )

    @staticmethod
    def _resolve_hand(frame_id: str) -> Hand:
        if frame_id == "left":
            return Hand.LEFT
        elif frame_id == "right":
            return Hand.RIGHT
        raise ValueError(f"Unexpected frame_id: {frame_id!r}, expected 'left' or 'right'")

    def _on_pose_bytes(self, data: bytes) -> None:
        """Decode LCM bytes into PoseStamped and take it as a controller pose."""
        self._on_pose(PoseStamped.lcm_decode(data))

    def _on_pose(self, msg: PoseStamped) -> None:
        """Store a controller pose from the browser, turned into the robot frame."""
        hand = self._resolve_hand(msg.frame_id)
        robot_pose = webxr_to_robot(msg, is_left_controller=(hand == Hand.LEFT))
        with self._lock:
            self._current_poses[hand] = robot_pose
            self._last_pose_update[hand] = time.monotonic()

    def _on_joy_bytes(self, data: bytes) -> bool:
        """Decode LCM bytes into Joy and take it as controller buttons."""
        return self._on_joy(Joy.lcm_decode(data))

    def _on_joy(self, msg: Joy) -> bool:
        """Store a controller's buttons and axes; False if the layout is malformed."""
        hand = self._resolve_hand(msg.frame_id)
        try:
            controller = WebXRControllerState.from_joy(msg, is_left=(hand == Hand.LEFT))
        except ValueError:
            logger.warning(
                f"Malformed Joy for {hand.name}: axes={len(msg.axes or [])}, buttons={len(msg.buttons or [])}"
            )
            with self._lock:
                self._controllers[hand] = None
                self._last_controller_update[hand] = None
                self._is_engaged[hand] = False
                self._initial_poses[hand] = None
            return False
        with self._lock:
            self._controllers[hand] = controller
            self._last_controller_update[hand] = time.monotonic()
        return True

    def _start_server(self) -> None:
        """Start the embedded FastAPI server with HTTPS in a daemon thread."""
        if self._web_server_thread is not None and self._web_server_thread.is_alive():
            logger.warning("Web server already running")
            return

        if self._web_server is None:
            return

        self._web_server_thread = threading.Thread(
            target=self._web_server.run,
            kwargs={"ssl": True, "ssl_certs_dir": WRITE_ROOT / "assets" / "teleop_certs"},
            daemon=True,
            name="WebXRTeleopWebServer",
        )
        self._web_server_thread.start()
        for url in self._web_server.get_urls("/teleop", ssl=True):
            logger.info("WebXR teleop web server started", url=url)

    def _stop_server(self) -> None:
        """Shutdown the embedded web server."""
        if self._web_server is None:
            return
        self._web_server.shutdown()
        if self._web_server_thread is not None:
            self._web_server_thread.join(timeout=3)
            self._web_server_thread = None
        logger.info("WebXR teleop web server stopped")

    def _start_control_loop(self) -> None:
        """Start the control loop thread."""
        if self._control_loop_thread is not None and self._control_loop_thread.is_alive():
            return

        self._stop_event.clear()
        self._control_loop_thread = threading.Thread(
            target=self._control_loop,
            daemon=True,
            name="WebXRTeleopControlLoop",
        )
        self._control_loop_thread.start()
        logger.info(f"Control loop started at {self.config.control_loop_hz} Hz")

    def _stop_control_loop(self) -> None:
        """Stop the control loop thread."""
        self._stop_event.set()
        if self._control_loop_thread is not None:
            self._control_loop_thread.join(timeout=1.0)
            self._control_loop_thread = None
        logger.info("Control loop stopped")

    def _control_loop(self) -> None:
        """
        Holds self._lock for the entire iteration so overridable methods
        don't need to acquire it themselves.
        """
        period = 1.0 / self.config.control_loop_hz

        while not self._stop_event.is_set():
            loop_start = time.perf_counter()
            try:
                with self._lock:
                    self._expire_stale_state(time.monotonic())
                    self._handle_engage()

                    for hand in Hand:
                        if not self._should_publish(hand):
                            continue
                        output_pose = self._get_output_pose(hand)
                        if output_pose is not None:
                            self._publish_msg(hand, output_pose)

                    # Always publish buttons regardless of engage state,
                    # so UI/listeners can react to button presses (e.g., trigger engage).
                    left = self._controllers.get(Hand.LEFT)
                    right = self._controllers.get(Hand.RIGHT)
                    self._publish_button_state(left, right)
            except Exception:
                logger.exception("Error in teleop control loop")

            elapsed = time.perf_counter() - loop_start
            sleep_time = period - elapsed
            if sleep_time > 0:
                self._stop_event.wait(sleep_time)

    def _handle_engage(self) -> None:
        """Check for engage button press and update per-hand engage state.

        Override to customize which button/action triggers engage.
        Default: Each controller's primary button (X/A) hold engages that hand.
        """
        for hand in Hand:
            controller = self._controllers.get(hand)
            if controller is None:
                continue
            if controller.primary:
                if not self._is_engaged[hand]:
                    self._engage(hand)
            else:
                if self._is_engaged[hand]:
                    self._disengage(hand)

    def _should_publish(self, hand: Hand) -> bool:
        """Check if we should publish commands for a hand.

        Override to add custom conditions.
        Default: Returns True if the hand is engaged.
        """
        return self._is_engaged[hand]

    def _get_output_pose(self, hand: Hand) -> PoseStamped | None:
        """Get the pose to publish for a controller.

        Override to customize pose computation (e.g., send absolute pose,
        apply scaling, add filtering).
        Default: Computes delta from initial pose.
        """
        current_pose = self._current_poses.get(hand)
        initial_pose = self._initial_poses.get(hand)

        if current_pose is None or initial_pose is None:
            return None

        delta = current_pose - initial_pose
        return PoseStamped(
            position=delta.position * self._translation_scale,
            orientation=delta.orientation,
            ts=current_pose.ts,
            frame_id=current_pose.frame_id,
        )

    def _set_translation_scale(self, translation_scale: float) -> None:
        """Set the positive multiplier applied to controller position deltas."""
        if not math.isfinite(translation_scale) or translation_scale <= 0.0:
            raise ValueError("translation_scale must be finite and positive")
        with self._lock:
            self._translation_scale = translation_scale

    def _publish_msg(self, hand: Hand, output_msg: PoseStamped) -> None:
        """Publish message for a controller.

        Override to customize output (e.g., convert to Twist, scale values).
        """
        if hand == Hand.LEFT:
            self.left_controller_output.publish(output_msg)
        else:
            self.right_controller_output.publish(output_msg)

    def _publish_button_state(
        self,
        left: WebXRControllerState | None,
        right: WebXRControllerState | None,
    ) -> None:
        """Publish button states for both controllers.

        Override to customize button output format (e.g., different bit layout,
        keep analog values, add extra streams).
        """
        buttons = Buttons.from_controllers(left, right)
        self._publish_buttons(buttons)

    def _publish_buttons(self, buttons: Buttons) -> None:
        """Publish raw state and stable digital button edges."""
        self.teleop_buttons.publish(buttons)
        now = time.monotonic()
        observed = buttons.data & Buttons.DIGITAL_MASK
        pressed = 0
        released = 0
        for bit in Buttons.BITS.values():
            mask = 1 << bit
            value = bool(observed & mask)
            stable = bool(self._debounced_buttons & mask)
            if value == stable:
                self._button_candidates.pop(bit, None)
                continue
            candidate = self._button_candidates.get(bit)
            if candidate is None or candidate[0] != value:
                self._button_candidates[bit] = (value, now)
                continue
            if now - candidate[1] < BUTTON_DEBOUNCE_S:
                continue
            self._button_candidates.pop(bit, None)
            if value:
                self._debounced_buttons |= mask
                pressed |= mask
            else:
                self._debounced_buttons &= ~mask
                released |= mask
        if pressed:
            self.button_pressed.publish(Buttons(pressed))
            self._on_buttons_pressed(Buttons(pressed))
        if released:
            self.button_released.publish(Buttons(released))

    def _on_buttons_pressed(self, pressed: Buttons) -> None:
        """Override to react to debounced button presses."""

    def _release_all_buttons(self) -> None:
        """Emit release edges without debounce when input ownership disappears."""
        released = self._debounced_buttons
        self._debounced_buttons = 0
        self._button_candidates.clear()
        if released:
            self.button_released.publish(Buttons(released))
