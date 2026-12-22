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

import asyncio
from collections.abc import Awaitable, Callable, Iterator
import json
import logging
from types import SimpleNamespace
from typing import Any, cast

from fastapi import FastAPI
from fastapi.testclient import TestClient
import pytest
import pytest_mock

from dimos.imitation.collection.episode import EpisodeStatus
from dimos.msgs.geometry_msgs.PoseStamped import PoseStamped
from dimos.msgs.geometry_msgs.Vector3 import Vector3
from dimos.msgs.sensor_msgs.Joy import Joy
from dimos.msgs.std_msgs.String import String
from dimos.teleop.webxr.body_tracking import BodyTrackingSnapshot
from dimos.teleop.webxr.controller_types import (
    Buttons,
    Hand,
    ThumbstickState,
    WebXRControllerState,
)
from dimos.teleop.webxr.extensions import ArmTeleopModule, Go2TeleopModule, HandTeleopModule
from dimos.teleop.webxr.humanoid import HumanoidWebXRTeleopModule
from dimos.teleop.webxr.module import WebXRTeleopModule, _ws_send_text


async def test_sonic_forwards_raw_head_and_controller_poses_for_joint_calibration(mocker):
    module = HumanoidWebXRTeleopModule()
    head = mocker.patch.object(module.head_pose, "publish")
    hand = mocker.patch.object(module.left_controller_output, "publish")
    try:
        left = PoseStamped(ts=10.0, frame_id="left", position=Vector3(-0.2, 1.2, -0.3))
        viewer = PoseStamped(ts=10.0, frame_id="head", position=Vector3(0, 1.6, 0))
        module._on_pose(left)
        await module.handle_webxr_head(viewer)
        assert module._get_output_pose(Hand.LEFT) is left
        head.assert_called_once_with(viewer)
        hand.assert_called_once_with(left)
        assert not module._should_publish(Hand.LEFT)
    finally:
        module.stop()


def test_sonic_sticks_publish_movement_and_one_stop_then_leave_desktop_uncontested(mocker):
    module = HumanoidWebXRTeleopModule()
    publish = mocker.patch.object(module.tele_cmd_vel, "publish")
    buttons = mocker.patch.object(module, "_publish_buttons")
    try:
        module._publish_button_state(None, None)
        publish.assert_not_called()
        buttons.assert_not_called()
        module._publish_button_state(
            WebXRControllerState(thumbstick=ThumbstickState(x=0.5, y=-1.0)),
            WebXRControllerState(thumbstick=ThumbstickState(x=-0.5, y=0.0)),
        )
        movement = publish.call_args.args[0]
        assert movement.linear.x == 0.5
        assert movement.linear.y == -0.125
        assert movement.angular.z == 0.3
        module._publish_button_state(None, None)
        assert publish.call_count == 2
        assert buttons.call_count == 1
        module._publish_button_state(
            WebXRControllerState(primary=True), WebXRControllerState(primary=True)
        )
        assert publish.call_count == 3
        assert publish.call_args.args[0].linear.x == 0.0
        module._publish_button_state(None, None)
        assert publish.call_count == 3
    finally:
        module.stop()


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("binary", [False, True], ids=["stream", "websocket"])
@pytest.mark.parametrize(
    "policy",
    [
        "sonic",
        "humanoid_gpt",
        "holosoma_local",
        "holosoma_global_mocap",
        "holosoma_global_superodom",
    ],
)
def test_stick_click_between_control_ticks(
    policy: str, side: str, binary: bool, mocker: pytest_mock.MockerFixture
) -> None:
    module = HumanoidWebXRTeleopModule(policy=policy)
    publish = mocker.patch.object(module.teleop_buttons, "publish")
    mocker.patch.object(module.tele_cmd_vel, "publish")

    def send(hand: str, pressed: bool) -> None:
        packet = Joy(
            ts=1.0,
            frame_id=hand,
            axes=[0.0, 0.0, 0.0, 0.0],
            buttons=[0, 0, 0, int(pressed), 0, 0, 0],
        )
        if binary:
            assert module._dispatch_binary_message(packet.lcm_encode())
        else:
            module._on_stream_message(packet)

    try:
        send("left", False)
        send("right", False)
        # One complete click between samples, including a repeated held packet.
        send(side, True)
        send(side, True)
        send(side, False)
        module._publish_button_state(
            module._controllers[Hand.LEFT], module._controllers[Hand.RIGHT]
        )
        mask = 1 << Buttons.BITS[f"{side}_thumbstick"]
        assert [call.args[0].data for call in publish.call_args_list] == [mask, 0, 0]

        publish.reset_mock()
        # A click must never refresh an expired pair or resurrect a cached button.
        module._last_controller_update[Hand.LEFT if side == "right" else Hand.RIGHT] = None
        send(side, True)
        send(side, False)
        publish.assert_not_called()
    finally:
        module.stop()


def test_sonic_controller_input_survives_subsecond_gap_then_expires(mocker):
    module = HumanoidWebXRTeleopModule()
    publish = mocker.patch.object(module, "_publish_buttons")
    try:
        with module._lock:
            for hand in Hand:
                module._controllers[hand] = WebXRControllerState(is_left=hand == Hand.LEFT)
                module._last_controller_update[hand] = 10.0

            module._expire_stale_state(10.8)
            module._publish_button_state(
                module._controllers[Hand.LEFT], module._controllers[Hand.RIGHT]
            )
            publish.assert_called_once()

            module._expire_stale_state(11.01)
            module._publish_button_state(
                module._controllers[Hand.LEFT], module._controllers[Hand.RIGHT]
            )
            assert module._controllers[Hand.LEFT] is None
            assert module._controllers[Hand.RIGHT] is None
            publish.assert_called_once()
    finally:
        module.stop()


@pytest.mark.parametrize("state", ["unavailable", "empty", "tracking"])
def test_body_debug_logging_reports_received_snapshots(module, mocker, state) -> None:
    logger = mocker.patch("dimos.teleop.webxr.module.logger")
    logger.isEnabledFor.return_value = True
    clock = mocker.patch("dimos.teleop.webxr.module.time")
    clock.monotonic.side_effect = [1000.0, 1001.0, 1005.0, 1006.0, 1010.0]
    publish = mocker.patch.object(module.body_tracking, "publish")
    joints = {
        "vendor-joint": {
            "position": [0.12345, 1.23456, -0.34567],
            "orientation": [0.0, 0.0, 0.0, 1.0],
        }
    }
    payload = json.dumps(
        {
            "type": "body_tracking_snapshot",
            "capture_time_s": 1.0,
            "frame_id": "bounded-floor",
            "joints": None if state == "unavailable" else {} if state == "empty" else joints,
        }
    )

    for _ in range(2):
        assert module._dispatch_text_message(payload)
    logger.debug.assert_not_called()
    assert module._dispatch_text_message(payload)
    logger.debug.assert_called_once_with(
        "WebXR body tracking health",
        snapshot_rate_hz=0.4,
        state=state,
        reference_space="bounded-floor",
        resolved_joint_count=1 if state == "tracking" else 0,
        joint_positions={"vendor-joint": (0.123, 1.235, -0.346)} if state == "tracking" else {},
    )
    assert module._dispatch_text_message(payload)
    assert logger.debug.call_count == 1
    assert module._dispatch_text_message(payload)
    assert logger.debug.call_count == 2
    assert logger.debug.call_args.kwargs["snapshot_rate_hz"] == 0.4
    assert logger.info.call_count == (1 if state == "tracking" else 0)
    logger.warning.assert_not_called()
    assert publish.call_count == 5


def test_body_acquisition_logs_once_without_debug_and_resets_on_start(module, mocker) -> None:
    logger = mocker.patch("dimos.teleop.webxr.module.logger")
    logger.isEnabledFor.return_value = False
    clock = mocker.patch("dimos.teleop.webxr.module.time")
    publish = mocker.patch.object(module.body_tracking, "publish")
    mocker.patch("dimos.teleop.webxr.module.TeleopWebServer")
    mocker.patch.object(module, "_setup_routes")
    mocker.patch.object(module, "_start_server")
    mocker.patch.object(module, "_start_control_loop")
    snapshot = {
        "type": "body_tracking_snapshot",
        "capture_time_s": 1.0,
        "frame_id": "local-floor",
        "joints": None,
    }
    assert module._dispatch_text_message(json.dumps(snapshot))
    snapshot["joints"] = {}
    assert module._dispatch_text_message(json.dumps(snapshot))
    logger.info.assert_not_called()
    snapshot["joints"] = {
        "hips": {"position": [0.0, 1.0, 0.0], "orientation": [0.0, 0.0, 0.0, 1.0]}
    }
    for _ in range(2):
        assert module._dispatch_text_message(json.dumps(snapshot))
    logger.info.assert_called_once_with(
        "WebXR body tracking acquired", reference_space="local-floor", resolved_joint_count=1
    )
    logger.isEnabledFor.assert_called_with(logging.DEBUG)
    logger.debug.assert_not_called()
    logger.warning.assert_not_called()
    clock.monotonic.assert_not_called()
    assert publish.call_count == 4

    module.start()
    logger.info.reset_mock()
    assert module._dispatch_text_message(json.dumps(snapshot))
    logger.info.assert_called_once_with(
        "WebXR body tracking acquired", reference_space="local-floor", resolved_joint_count=1
    )


def test_malformed_body_message_warns_without_logging_acquisition(module, mocker) -> None:
    logger = mocker.patch("dimos.teleop.webxr.module.logger")
    publish = mocker.patch.object(module.body_tracking, "publish")
    assert not module._dispatch_text_message('{"type":"body_tracking_snapshot"}')
    logger.warning.assert_called_once()
    logger.info.assert_not_called()
    logger.debug.assert_not_called()
    publish.assert_not_called()


@pytest.fixture
def module() -> Iterator[WebXRTeleopModule]:
    module = WebXRTeleopModule(server_port=9443)
    try:
        yield module
    finally:
        module.stop()


def _setup_test_app(
    module: WebXRTeleopModule,
    mocker: pytest_mock.MockerFixture,
) -> FastAPI:
    app = FastAPI()
    web_server = mocker.Mock(app=app)
    module._web_server = cast("Any", web_server)
    module._setup_routes()
    return app


def test_webxr_web_server_is_initialized_during_start(
    module: WebXRTeleopModule, mocker: pytest_mock.MockerFixture
) -> None:
    web_interface = mocker.patch("dimos.teleop.webxr.module.TeleopWebServer")
    setup_routes = mocker.patch.object(module, "_setup_routes")
    start_server = mocker.patch.object(module, "_start_server")
    start_control_loop = mocker.patch.object(module, "_start_control_loop")

    module.start()

    web_interface.assert_called_once_with(host="0.0.0.0", port=9443)
    setup_routes.assert_called_once_with()
    start_server.assert_called_once_with()
    start_control_loop.assert_called_once_with()


def test_build_subscribes_to_episode_status(
    module: WebXRTeleopModule, mocker: pytest_mock.MockerFixture
) -> None:
    module.status._transport = mocker.MagicMock()
    subscribe = mocker.patch.object(module.status, "subscribe", return_value=mocker.MagicMock())

    module.build()

    subscribe.assert_called_once_with(module._on_episode_status)


def test_unknown_joy_controller_identity_is_rejected(
    module: WebXRTeleopModule, mocker: pytest_mock.MockerFixture
) -> None:
    mocker.patch(
        "dimos.teleop.webxr.module.Joy.lcm_decode",
        return_value=SimpleNamespace(frame_id="unknown"),
    )

    with pytest.raises(ValueError, match="Unexpected frame_id"):
        module._on_joy_bytes(b"data")


def test_websocket_text_message_is_sent(
    module: WebXRTeleopModule, mocker: pytest_mock.MockerFixture
) -> None:
    ws = mocker.MagicMock()
    ws.send_text = mocker.AsyncMock()

    assert module._loop is not None
    asyncio.run_coroutine_threadsafe(_ws_send_text(ws, '{"type":"status"}'), module._loop).result(
        timeout=5
    )

    ws.send_text.assert_awaited_once_with('{"type":"status"}')


def _episode_status() -> EpisodeStatus:
    return EpisodeStatus(
        ts=123.0,
        state="recording",
        episodes_saved=12,
        episodes_discarded=1,
        last_event="start",
        task_label="Pick up red mug",
    )


def test_episode_status_is_cached_and_broadcast(
    module: WebXRTeleopModule,
    mocker: pytest_mock.MockerFixture,
) -> None:
    broadcast = mocker.patch.object(module, "_broadcast_text")
    mocker.patch("dimos.teleop.webxr.module.time.time", return_value=165.5)

    module._on_episode_status(String(_episode_status().to_json()))

    assert module._latest_episode_status == _episode_status()
    payload = json.loads(broadcast.call_args.args[0])
    assert payload == {
        "type": "episode_status",
        "elapsed_s": 42.5,
        "ts": 123.0,
        "state": "recording",
        "episodes_saved": 12,
        "episodes_discarded": 1,
        "last_event": "start",
        "task_label": "Pick up red mug",
    }


def test_connected_client_receives_latest_episode_status(
    module: WebXRTeleopModule,
    mocker: pytest_mock.MockerFixture,
) -> None:
    module._latest_episode_status = _episode_status()
    broadcast = mocker.patch.object(module, "_broadcast_text")

    assert module._client_connected(mocker.MagicMock()) is True

    payload = json.loads(broadcast.call_args.args[0])
    assert payload["type"] == "episode_status"
    assert payload["episodes_saved"] == 12


def test_connected_client_without_episode_status_does_not_show_collection_hud(
    module: WebXRTeleopModule,
    mocker: pytest_mock.MockerFixture,
) -> None:
    broadcast = mocker.patch.object(module, "_broadcast_text")

    assert module._client_connected(mocker.MagicMock()) is True

    broadcast.assert_not_called()


def test_control_client_disconnect_clears_state(
    module: WebXRTeleopModule, mocker: pytest_mock.MockerFixture
) -> None:
    first = mocker.MagicMock()
    published: list[Buttons] = []
    module.teleop_buttons.subscribe(published.append)
    pose = mocker.MagicMock(spec=PoseStamped)
    assert module._client_connected(first) is True
    with module._lock:
        for hand in Hand:
            module._is_engaged[hand] = True
            module._initial_poses[hand] = pose
            module._current_poses[hand] = pose
            module._controllers[hand] = WebXRControllerState(primary=True)

    module._client_disconnected(first)

    status = module.get_status()
    assert status.left_engaged is False
    assert status.right_engaged is False
    assert status.left_pose is None
    assert status.right_pose is None
    assert status.buttons.data == 0
    assert published[-1].data == 0


def test_websocket_rejects_additional_control_client(
    module: WebXRTeleopModule, mocker: pytest_mock.MockerFixture
) -> None:
    endpoint: Callable[[Any], Awaitable[None]] | None = None
    app = mocker.MagicMock()
    app.get.side_effect = lambda *_args, **_kwargs: lambda fn: fn

    def capture_websocket(*_args: Any, **_kwargs: Any) -> Callable[[Any], Any]:
        def decorator(fn: Callable[[Any], Awaitable[None]]) -> Callable[[Any], Awaitable[None]]:
            nonlocal endpoint
            endpoint = fn
            return fn

        return decorator

    app.websocket.side_effect = capture_websocket
    web_server = mocker.MagicMock()
    web_server.app = app
    module._web_server = web_server
    module._setup_routes()
    assert module._client_connected(mocker.MagicMock()) is True
    ws = mocker.MagicMock()
    ws.accept = mocker.AsyncMock()
    ws.close = mocker.AsyncMock()
    ws.receive_bytes = mocker.AsyncMock()

    assert endpoint is not None
    assert module._loop is not None
    asyncio.run_coroutine_threadsafe(endpoint(ws), module._loop).result(timeout=5.0)

    ws.accept.assert_awaited_once_with()
    ws.close.assert_awaited_once_with(
        code=1008, reason="A WebXR control client is already connected"
    )
    ws.receive_bytes.assert_not_awaited()


def test_websocket_dispatches_binary_and_text_messages(
    module: WebXRTeleopModule,
    mocker: pytest_mock.MockerFixture,
) -> None:
    app = _setup_test_app(module, mocker)
    dispatch_binary = mocker.patch.object(module, "_dispatch_binary_message")
    dispatch_text = mocker.patch.object(module, "_dispatch_text_message")

    with TestClient(app) as client:
        with client.websocket_connect("/ws") as websocket:
            websocket.send_bytes(b"controller")
            websocket.send_text('{"type":"body_tracking_snapshot"}')

    dispatch_binary.assert_called_once_with(b"controller")
    dispatch_text.assert_called_once_with('{"type":"body_tracking_snapshot"}')


def test_first_client_connection_rejects_stale_cached_state(
    module: WebXRTeleopModule, mocker: pytest_mock.MockerFixture
) -> None:
    with module._lock:
        module._is_engaged[Hand.RIGHT] = True
        module._current_poses[Hand.RIGHT] = mocker.MagicMock(spec=PoseStamped)
        module._controllers[Hand.RIGHT] = WebXRControllerState(primary=True)

    assert module._client_connected(mocker.MagicMock()) is True

    status = module.get_status()
    assert status.right_engaged is False
    assert status.right_pose is None
    assert status.buttons.data == 0


def test_stale_controller_input_disengages_hand(
    module: WebXRTeleopModule, mocker: pytest_mock.MockerFixture
) -> None:
    pose = mocker.MagicMock(spec=PoseStamped)
    now = 10.0
    with module._lock:
        module._is_engaged[Hand.RIGHT] = True
        module._initial_poses[Hand.RIGHT] = pose
        module._current_poses[Hand.RIGHT] = pose
        module._controllers[Hand.RIGHT] = WebXRControllerState(primary=True)
        module._last_pose_update[Hand.RIGHT] = now
        module._last_controller_update[Hand.RIGHT] = now - module.config.input_timeout_s - 0.1
        module._expire_stale_state(now)

    status = module.get_status()
    assert status.right_engaged is False
    assert status.right_pose is pose
    assert status.buttons.data == 0


def test_stop_publishes_safe_button_state(
    module: WebXRTeleopModule, mocker: pytest_mock.MockerFixture
) -> None:
    published: list[Buttons] = []
    module.teleop_buttons.subscribe(published.append)
    module._controllers[Hand.RIGHT] = WebXRControllerState(primary=True)
    module._is_engaged[Hand.RIGHT] = True
    mocker.patch.object(module, "_stop_control_loop")
    mocker.patch.object(module, "_stop_server")

    module.stop()

    assert module.get_status().right_engaged is False
    assert published[-1].data == 0


def test_button_edges_are_debounced_and_not_repeated_while_held(
    module: WebXRTeleopModule, mocker: pytest_mock.MockerFixture
) -> None:
    pressed = mocker.patch.object(module.button_pressed, "publish")
    released = mocker.patch.object(module.button_released, "publish")
    mocker.patch(
        "dimos.teleop.webxr.module.time.monotonic",
        side_effect=[0.0, 0.049, 0.05, 1.0, 1.01, 1.06],
    )
    held = Buttons()
    held.right_primary = True

    module._publish_buttons(held)
    module._publish_buttons(held)
    module._publish_buttons(held)
    module._publish_buttons(held)
    module._publish_buttons(Buttons())
    module._publish_buttons(Buttons())

    pressed.assert_called_once()
    assert pressed.call_args.args[0].right_primary
    released.assert_called_once()
    assert released.call_args.args[0].right_primary


def test_button_edges_can_contain_simultaneous_digital_buttons(
    module: WebXRTeleopModule, mocker: pytest_mock.MockerFixture
) -> None:
    publish = mocker.patch.object(module.button_pressed, "publish")
    mocker.patch(
        "dimos.teleop.webxr.module.time.monotonic",
        side_effect=[0.0, 0.05],
    )
    buttons = Buttons()
    buttons.left_secondary = True
    buttons.right_primary = True

    module._publish_buttons(buttons)
    module._publish_buttons(buttons)

    publish.assert_called_once()
    edge = publish.call_args.args[0]
    assert edge.left_secondary
    assert edge.right_primary


def test_analog_trigger_bits_do_not_emit_button_edges(
    module: WebXRTeleopModule, mocker: pytest_mock.MockerFixture
) -> None:
    pressed = mocker.patch.object(module.button_pressed, "publish")
    released = mocker.patch.object(module.button_released, "publish")
    buttons = Buttons()
    buttons.pack_analog_triggers(1.0, 1.0)

    module._publish_buttons(buttons)
    module._publish_buttons(buttons)

    pressed.assert_not_called()
    released.assert_not_called()


def test_disconnect_releases_debounced_buttons_immediately(
    module: WebXRTeleopModule, mocker: pytest_mock.MockerFixture
) -> None:
    publish = mocker.patch.object(module.button_released, "publish")
    module._debounced_buttons = 1 << Buttons.BITS["right_primary"]

    module._release_all_buttons()

    publish.assert_called_once()
    assert publish.call_args.args[0].right_primary
    assert module._debounced_buttons == 0


def test_zero_button_moves_every_group_to_zero(mocker: pytest_mock.MockerFixture) -> None:
    module = ArmTeleopModule(server_port=9443, zero_button="B")
    manipulation = mocker.Mock()
    manipulation.list_planning_groups.return_value = (
        SimpleNamespace(id="manipulator", joint_names=("joint1", "joint2")),
    )
    module._manipulation = manipulation
    thread = mocker.patch("dimos.teleop.webxr.extensions.threading.Thread")
    mocker.patch("dimos.teleop.webxr.module.time.monotonic", side_effect=[0.0, 0.1])
    buttons = Buttons()
    buttons.right_secondary = True
    try:
        module._publish_buttons(buttons)
        module._publish_buttons(buttons)
        mocker.stopall()
        thread.assert_called_once_with(target=module._move_to_zero, daemon=True)
        module._move_to_zero()
    finally:
        module.stop()

    target = manipulation.plan_to_joints.call_args.args[0]["manipulator"]
    assert target.name == ["joint1", "joint2"]
    assert list(target.position) == [0.0, 0.0]
    manipulation.execute.assert_called_once_with(
        blocking=False, plan_id=manipulation.plan_to_joints.return_value.plan.plan_id
    )


def test_go2_stale_input_publishes_zero_velocity(mocker: pytest_mock.MockerFixture) -> None:
    module = Go2TeleopModule()
    publish = mocker.patch.object(module.cmd_vel, "publish")
    try:
        with module._lock:
            module._controllers[Hand.LEFT] = WebXRControllerState(primary=True)
            module._last_controller_update[Hand.LEFT] = 1.0
            module._expire_stale_state(1.0 + module.config.input_timeout_s + 0.1)

        twist = publish.call_args.args[0]
        assert twist.linear.x == 0.0
        assert twist.linear.y == 0.0
        assert twist.angular.z == 0.0
    finally:
        module.stop()


def test_default_webxr_config_does_not_request_body_tracking(
    module: WebXRTeleopModule,
) -> None:
    assert module._webxr_client_config() == {
        "body_tracking_mode": "off",
        "session_modes": ["immersive-ar", "immersive-vr"],
        "session_options": {
            "requiredFeatures": ["local-floor"],
            "optionalFeatures": ["hand-tracking"],
        },
    }


@pytest.mark.parametrize(
    ("mode", "session_modes", "required_features", "optional_features"),
    [
        (
            "optional",
            ["immersive-ar", "immersive-vr"],
            ["local-floor"],
            ["hand-tracking", "bounded-floor", "body-tracking"],
        ),
        (
            "required",
            ["immersive-ar"],
            ["local-floor", "body-tracking"],
            ["hand-tracking", "bounded-floor"],
        ),
    ],
)
def test_enabled_webxr_config_requests_body_tracking(
    mode,
    session_modes,
    required_features,
    optional_features,
) -> None:
    module = WebXRTeleopModule(body_tracking_mode=mode)
    try:
        assert module._webxr_client_config() == {
            "body_tracking_mode": mode,
            "session_modes": session_modes,
            "session_options": {
                "requiredFeatures": required_features,
                "optionalFeatures": optional_features,
            },
        }
    finally:
        module.stop()


def test_webxr_config_route_exposes_body_tracking_mode(
    mocker: pytest_mock.MockerFixture,
) -> None:
    module = WebXRTeleopModule(body_tracking_mode="required")
    app = _setup_test_app(module, mocker)

    try:
        with TestClient(app) as client:
            response = client.get("/teleop/config")

        assert response.status_code == 200
        assert response.json() == module._webxr_client_config()
    finally:
        module.stop()


def test_go2_accepts_pico_six_button_joystick(
    mocker: pytest_mock.MockerFixture,
) -> None:
    module = Go2TeleopModule()
    publish = mocker.patch.object(module.cmd_vel, "publish")
    joy = Joy(
        ts=1.0,
        frame_id="left",
        axes=[0.25, -0.75, 0.0, 0.0],
        buttons=[0, 0, 0, 0, 0, 0],
    )
    try:
        assert module._on_joy_bytes(joy.lcm_encode()) is True

        twist = publish.call_args.args[0]
        assert twist.linear.x == pytest.approx(0.75 * module.config.linear_speed)
        assert twist.linear.y == pytest.approx(-0.25 * module.config.linear_speed)
        assert twist.angular.z == 0.0
    finally:
        module.stop()


def test_go2_rejects_short_controller_packet_safely(
    mocker: pytest_mock.MockerFixture,
) -> None:
    module = Go2TeleopModule()
    publish = mocker.patch.object(module.cmd_vel, "publish")
    joy = Joy(
        ts=1.0,
        frame_id="left",
        axes=[0.25, -0.75, 0.0, 0.0],
        buttons=[0, 0, 0, 0, 0],
    )
    module._controllers[Hand.LEFT] = WebXRControllerState(thumbstick=ThumbstickState(y=-1.0))
    try:
        assert module._on_joy_bytes(joy.lcm_encode()) is False

        assert module._controllers[Hand.LEFT] is None
        publish.assert_called_once()
        twist = publish.call_args.args[0]
        assert twist.linear.x == 0.0
        assert twist.linear.y == 0.0
        assert twist.angular.z == 0.0
    finally:
        module.stop()


def test_go2_malformed_joy_clears_stale_state_and_publishes_zero_velocity(
    mocker: pytest_mock.MockerFixture,
) -> None:
    module = Go2TeleopModule()
    publish = mocker.patch.object(module.cmd_vel, "publish")
    mocker.patch(
        "dimos.teleop.webxr.module.Joy.lcm_decode",
        return_value=SimpleNamespace(frame_id="left", axes=[], buttons=[]),
    )
    module._controllers[Hand.LEFT] = WebXRControllerState(thumbstick=ThumbstickState(y=-1.0))
    try:
        assert module._on_joy_bytes(b"malformed") is False

        assert module._controllers[Hand.LEFT] is None
        publish.assert_called_once()
        twist = publish.call_args.args[0]
        assert twist.linear.x == 0.0
        assert twist.linear.y == 0.0
        assert twist.angular.z == 0.0
    finally:
        module.stop()


@pytest.mark.parametrize(
    ("filename", "export"),
    [("webxr_body.mjs", "captureBody"), ("tracking_timing.mjs", "scheduleTrackingFrame")],
)
def test_webxr_helpers_are_served_as_javascript(
    mocker: pytest_mock.MockerFixture,
    filename: str,
    export: str,
) -> None:
    module = WebXRTeleopModule()
    app = _setup_test_app(module, mocker)

    try:
        with TestClient(app) as client:
            response = client.get(f"/static/{filename}")

        assert response.status_code == 200
        assert response.headers["content-type"].startswith("text/javascript")
        assert f"export function {export}" in response.text
    finally:
        module.stop()


def test_go2_unknown_controller_identity_publishes_zero_velocity(
    mocker: pytest_mock.MockerFixture,
) -> None:
    module = Go2TeleopModule()
    publish = mocker.patch.object(module.cmd_vel, "publish")
    mocker.patch(
        "dimos.teleop.webxr.module.Joy.lcm_decode",
        return_value=SimpleNamespace(frame_id="unknown"),
    )
    module._controllers[Hand.LEFT] = WebXRControllerState(thumbstick=ThumbstickState(y=-1.0))
    try:
        with pytest.raises(ValueError, match="Unexpected frame_id"):
            module._on_joy_bytes(b"unknown")

        publish.assert_called_once()
        twist = publish.call_args.args[0]
        assert twist.linear.x == 0.0
        assert twist.linear.y == 0.0
        assert twist.angular.z == 0.0
    finally:
        module.stop()


def test_text_body_tracking_snapshot_is_published(
    module: WebXRTeleopModule,
    mocker: pytest_mock.MockerFixture,
) -> None:
    publish = mocker.patch.object(module.body_tracking, "publish")
    payload = json.dumps(
        {
            "type": "body_tracking_snapshot",
            "capture_time_s": 3.0,
            "frame_id": "bounded-floor",
            "joints": {
                "hips": {
                    "position": [1.0, 2.0, 3.0],
                    "orientation": [0.0, 0.0, 0.0, 1.0],
                }
            },
        }
    )

    accepted = module._dispatch_text_message(payload)

    assert accepted
    snapshot = publish.call_args.args[0]
    assert isinstance(snapshot, BodyTrackingSnapshot)
    assert snapshot.frame_id == "bounded-floor"
    assert snapshot.joints is not None
    assert snapshot.joints["hips"].position == (1.0, 2.0, 3.0)


def test_malformed_text_message_is_dropped(
    module: WebXRTeleopModule,
    mocker: pytest_mock.MockerFixture,
) -> None:
    publish = mocker.patch.object(module.body_tracking, "publish")

    accepted = module._dispatch_text_message('{"type": "unknown"}')

    assert not accepted
    publish.assert_not_called()


def test_binary_pose_dispatch_remains_on_existing_decoder(
    module: WebXRTeleopModule,
    mocker: pytest_mock.MockerFixture,
) -> None:
    body_publish = mocker.patch.object(module.body_tracking, "publish")
    pose = PoseStamped(ts=1.0, frame_id="left", position=[1.0, 2.0, 3.0])

    accepted = module._dispatch_binary_message(pose.lcm_encode())

    assert accepted
    assert module._current_poses[Hand.LEFT] is not None
    body_publish.assert_not_called()


def test_unknown_binary_message_is_dropped(
    module: WebXRTeleopModule,
    mocker: pytest_mock.MockerFixture,
) -> None:
    warning = mocker.patch("dimos.teleop.webxr.module.logger.warning")

    accepted = module._dispatch_binary_message(b"unknown-message")

    assert not accepted
    warning.assert_called_once_with(
        "Unknown WebXR message fingerprint",
        fingerprint=b"unknown-".hex(),
    )


def _right_controller_bytes() -> tuple[bytes, bytes]:
    """What the browser sends for a right controller with the grip held and the trigger at 0.25."""
    pose = PoseStamped(
        ts=1.0, frame_id="right", position=[0.1, 1.2, -0.3], orientation=[0.0, 0.0, 0.0, 1.0]
    )
    joy = Joy(ts=1.0, frame_id="right", axes=[0.0, 0.0, 0.25, 1.0], buttons=[0, 1, 0, 0, 0, 0, 0])
    return pose.lcm_encode(), joy.lcm_encode()


def test_stream_input_drives_the_arm_like_the_websocket(mocker: pytest_mock.MockerFixture) -> None:
    by_websocket = ArmTeleopModule()
    by_stream = ArmTeleopModule()
    pose_bytes, joy_bytes = _right_controller_bytes()
    try:
        assert by_websocket._dispatch_binary_message(pose_bytes)
        assert by_websocket._dispatch_binary_message(joy_bytes)
        # The stream's transport hands over the same bytes, already decoded.
        by_stream._on_stream_message(PoseStamped.lcm_decode(pose_bytes))
        by_stream._on_stream_message(Joy.lcm_decode(joy_bytes))

        assert by_stream._current_poses[Hand.RIGHT] == by_websocket._current_poses[Hand.RIGHT]
        assert by_stream._controllers[Hand.RIGHT] == by_websocket._controllers[Hand.RIGHT]
        assert by_stream._should_publish(Hand.RIGHT)
        assert by_stream._get_output_pose(Hand.RIGHT) == by_websocket._get_output_pose(Hand.RIGHT)

        gripper = mocker.patch.object(by_stream.right_gripper_command, "publish")
        buttons = mocker.patch.object(by_stream.teleop_buttons, "publish")
        by_stream._publish_button_state(None, by_stream._controllers[Hand.RIGHT])
        assert gripper.call_args.args[0].data == pytest.approx(0.75)
        assert buttons.call_args.args[0].right_grip
    finally:
        by_websocket.stop()
        by_stream.stop()


def test_build_subscribes_to_webxr_input_streams(
    module: WebXRTeleopModule, mocker: pytest_mock.MockerFixture
) -> None:
    subscribes = []
    for stream in (module.webxr_pose, module.webxr_joy):
        stream._transport = mocker.MagicMock()
        subscribes.append(mocker.patch.object(stream, "subscribe", return_value=mocker.MagicMock()))

    module.build()

    for subscribe in subscribes:
        subscribe.assert_called_once_with(module._on_stream_message)


def test_input_from_websocket_and_stream_warns_once(
    module: WebXRTeleopModule, mocker: pytest_mock.MockerFixture
) -> None:
    warning = mocker.patch("dimos.teleop.webxr.module.logger.warning")
    pose = PoseStamped(ts=1.0, frame_id="left", position=[1.0, 2.0, 3.0])

    for _ in range(2):
        module._note_input_source("websocket")
        module._on_stream_message(pose)

    warning.assert_called_once()
    assert module._current_poses[Hand.LEFT] is not None


def test_stream_message_for_an_unknown_hand_is_dropped(
    module: WebXRTeleopModule, mocker: pytest_mock.MockerFixture
) -> None:
    warning = mocker.patch("dimos.teleop.webxr.module.logger.warning")

    module._on_stream_message(PoseStamped(ts=1.0, frame_id="head"))

    warning.assert_called_once()
    assert module._current_poses == {Hand.LEFT: None, Hand.RIGHT: None}


def test_translation_scale_changes_pose_delta(module: WebXRTeleopModule) -> None:
    module._initial_poses[Hand.RIGHT] = PoseStamped(position=[1.0, 2.0, 3.0])
    module._current_poses[Hand.RIGHT] = PoseStamped(position=[1.2, 1.5, 4.0])

    module._set_translation_scale(2.0)

    output = module._get_output_pose(Hand.RIGHT)
    assert output is not None
    assert output.position.x == pytest.approx(0.4)
    assert output.position.y == pytest.approx(-1.0)
    assert output.position.z == pytest.approx(2.0)


@pytest.mark.parametrize("translation_scale", [0.0, -1.0, float("inf")])
def test_translation_scale_must_be_positive_and_finite(
    module: WebXRTeleopModule, translation_scale: float
) -> None:
    with pytest.raises(ValueError):
        module._set_translation_scale(translation_scale)

    assert module._translation_scale == 1.0


def test_arm_teleop_publishes_absolute_controller_pose() -> None:
    module = ArmTeleopModule()
    try:
        pose = PoseStamped(frame_id="left", position=[1.0, 2.0, 3.0])
        module._current_poses[Hand.LEFT] = pose
        module._initial_poses[Hand.LEFT] = PoseStamped(position=[0.5, 0.5, 0.5])

        assert module._get_output_pose(Hand.LEFT) is pose
    finally:
        module.stop()


def test_arm_teleop_publishes_pose_without_face_button_engagement() -> None:
    module = ArmTeleopModule()
    try:
        module._controllers[Hand.RIGHT] = WebXRControllerState(is_left=False)
        module._current_poses[Hand.RIGHT] = PoseStamped(frame_id="right")

        module._handle_engage()

        assert module._should_publish(Hand.RIGHT)
        assert not module._is_engaged[Hand.RIGHT]
    finally:
        module.stop()


def test_arm_teleop_publishes_normalized_gripper_opening_for_engaged_hand(
    mocker: pytest_mock.MockerFixture,
) -> None:
    module = ArmTeleopModule()
    try:
        left_publish = mocker.patch.object(module.left_gripper_command, "publish")
        right_publish = mocker.patch.object(module.right_gripper_command, "publish")
        left = WebXRControllerState(is_left=True, trigger=0.25, grip=1.0)
        right = WebXRControllerState(is_left=False, trigger=0.75, grip=0.0)

        module._publish_button_state(left, right)

        assert left_publish.call_args.args[0].data == pytest.approx(0.75)
        right_publish.assert_not_called()
    finally:
        module.stop()


@pytest.mark.parametrize(("grip", "enabled"), [(0.5, False), (0.5001, True)])
def test_arm_gripper_gate_uses_the_classified_grip_bit(
    mocker: pytest_mock.MockerFixture,
    grip: float,
    enabled: bool,
) -> None:
    module = ArmTeleopModule()
    try:
        publish = mocker.patch.object(module.right_gripper_command, "publish")

        module._publish_button_state(
            None,
            WebXRControllerState(is_left=False, trigger=0.25, grip=grip),
        )

        assert publish.called is enabled
    finally:
        module.stop()


def test_arm_teleop_logs_each_hand_engaging_and_disengaging(
    mocker: pytest_mock.MockerFixture,
) -> None:
    module = ArmTeleopModule()
    try:
        logger = mocker.patch("dimos.teleop.webxr.extensions.logger")
        held = WebXRControllerState(is_left=False, grip=1.0)

        module._publish_button_state(None, held)
        module._publish_button_state(None, held)
        module._publish_button_state(None, WebXRControllerState(is_left=False, grip=0.0))

        logged = [call.args[0] for call in logger.info.call_args_list]
        assert logged == ["RIGHT engaged.", "RIGHT disengaged."]
    finally:
        module.stop()


def test_hand_teleop_pinch_toggles_engagement(mocker: pytest_mock.MockerFixture) -> None:
    module = HandTeleopModule()
    try:
        publish = mocker.patch.object(module.teleop_buttons, "publish")
        module._current_poses[Hand.RIGHT] = mocker.Mock()
        module._controllers[Hand.RIGHT] = WebXRControllerState(
            is_left=False, primary=True, trigger=1.0
        )

        module._handle_engage()

        assert module._is_engaged[Hand.RIGHT]
        module._publish_button_state(None, module._controllers[Hand.RIGHT])
        assert publish.call_args.args[0].right_grip
        assert publish.call_args.args[0].right_trigger_analog == pytest.approx(1.0)

        module._handle_engage()

        assert module._is_engaged[Hand.RIGHT]

        module._controllers[Hand.RIGHT] = WebXRControllerState(is_left=False, primary=False)
        module._handle_engage()
        module._publish_button_state(None, module._controllers[Hand.RIGHT])
        assert publish.call_args.args[0].right_grip
        module._controllers[Hand.RIGHT] = WebXRControllerState(is_left=False, primary=True)
        module._handle_engage()

        assert not module._is_engaged[Hand.RIGHT]
        module._publish_button_state(None, module._controllers[Hand.RIGHT])
        assert not publish.call_args.args[0].right_grip
    finally:
        module.stop()


@pytest.mark.parametrize(
    "document",
    [
        "not json",
        '{"schema_version":2}',
        '{"schema_version":true}',
        '{"schema_version":1,"ts":null}',
    ],
)
def test_invalid_episode_document_keeps_the_previous_hud_state(module, mocker, document):
    broadcast = mocker.patch.object(module, "_broadcast_text")
    module._on_episode_status(String(_episode_status().to_json()))
    broadcast.reset_mock()
    module._on_episode_status(String(document))
    assert module._latest_episode_status == _episode_status()
    broadcast.assert_not_called()


def test_humanoid_direct_trigger_drives_dex1_without_grip_chord_and_suppresses_idle_noise(mocker):
    mod = HumanoidWebXRTeleopModule()
    try:
        left_pub = mocker.patch.object(mod.left_gripper_command, "publish")
        right_pub = mocker.patch.object(mod.right_gripper_command, "publish")
        mocker.patch.object(mod.teleop_buttons, "publish")
        mocker.patch.object(mod.tele_cmd_vel, "publish")

        # Idle zero triggers must not spam gripper commands before operator touches them.
        idle_l = WebXRControllerState(is_left=True, trigger=0.005, grip=0.0)
        idle_r = WebXRControllerState(is_left=False, trigger=0.0, grip=0.0)
        mod._publish_button_state(idle_l, idle_r)
        left_pub.assert_not_called()
        right_pub.assert_not_called()

        # Pulling right trigger directly (grip=0) closes right gripper proportionally.
        pull_r = WebXRControllerState(is_left=False, trigger=0.60, grip=0.0)
        mod._publish_button_state(idle_l, pull_r)
        left_pub.assert_not_called()
        right_pub.assert_called_once()
        assert right_pub.call_args.args[0].data == pytest.approx(0.40)

        # Repeating unchanged trigger doesn't spam; releasing back to 0 opens gripper once.
        mod._publish_button_state(idle_l, pull_r)
        assert right_pub.call_count == 1
        mod._publish_button_state(idle_l, idle_r)
        assert right_pub.call_count == 2
        assert right_pub.call_args.args[0].data == pytest.approx(1.0)
    finally:
        mod.stop()


async def test_multi_cam_hello_routes_tagged_channels_and_backpressures_busy_client(mocker):
    import numpy as np

    from dimos.msgs.sensor_msgs.Image import Image, ImageFormat

    mod = HumanoidWebXRTeleopModule()
    try:
        ws = mocker.MagicMock()
        sent: list[bytes] = []

        async def record_send(data: bytes) -> None:
            sent.append(data)

        ws.send_bytes = mocker.AsyncMock(side_effect=record_send)
        mod._ws_loop = asyncio.get_running_loop()
        assert mod._client_connected(ws)
        assert mod._handle_client_control_text(ws, '{"type":"client_hello","multi_cam":true}')

        frame = Image(data=np.zeros((16, 16, 3), dtype=np.uint8), format=ImageFormat.RGB)
        # Mark channel 0 busy to verify backpressure drops overlapping frames without queueing.
        with mod._clients_lock:
            mod._video_busy.add((ws, 0))
        await mod.handle_color_image(frame)
        await asyncio.sleep(0.02)
        assert sent == []

        with mod._clients_lock:
            mod._video_busy.discard((ws, 0))
        await mod.handle_color_image(frame)
        mod._on_left_wrist_image(frame)
        mod._on_right_wrist_image(frame)
        await asyncio.sleep(0.05)

        prefixes = sorted(b[:4] for b in sent)
        assert prefixes == [b"CAM\x00", b"CAM\x01", b"CAM\x02"]
        assert all(b[4:6] == b"\xff\xd8" for b in sent)
    finally:
        mod.stop()


def test_control_action_and_client_hello_publish_teleop_control_command(mocker):
    mod = HumanoidWebXRTeleopModule()
    try:
        pub = mocker.patch.object(mod.teleop_control_command, "publish")
        ws = mocker.MagicMock()

        assert mod._handle_client_control_text(ws, '{"type":"client_hello","multi_cam":true}')
        assert pub.call_count == 1
        assert json.loads(pub.call_args.args[0].data) == {"action": "status"}

        for action in ("activate", "arm_dry_run", "disarm", "stop_motion", "estop", "status"):
            assert mod._handle_client_control_text(
                ws, json.dumps({"type": "control_action", "action": action})
            )
            assert json.loads(pub.call_args.args[0].data) == {"action": action}

        # Unknown / malformed actions are rejected.
        before = pub.call_count
        assert not mod._handle_client_control_text(
            ws, '{"type":"control_action","action":"rm_rf"}'
        )
        assert pub.call_count == before
    finally:
        mod.stop()
