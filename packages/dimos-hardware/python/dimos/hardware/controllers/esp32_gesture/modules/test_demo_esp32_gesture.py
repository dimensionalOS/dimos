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

from collections.abc import Iterator

import pytest

from dimos.hardware.controllers.esp32_gesture.modules.demo_esp32_gesture import DemoEsp32Gesture
from dimos.msgs.sensor_msgs.Joy import Joy


@pytest.fixture
def module() -> Iterator[DemoEsp32Gesture]:
    module = DemoEsp32Gesture(address="aa:bb:cc:dd:ee:01", press_hold_s=0)
    try:
        yield module
    finally:
        module.stop()


def published(publish) -> list[Joy]:  # type: ignore[no-untyped-def]
    return [call.args[0] for call in publish.call_args_list]


def test_gesture_is_published_as_a_tap_on_joy(module: DemoEsp32Gesture, mocker) -> None:
    publish = mocker.patch.object(module.gesture_joy, "publish")

    module._on_payload(bytes([0, 0, 1, 20, 1]), now=0.0)  # baseline
    module._on_payload(bytes([0, 1, 2, 35, 2]), now=0.1)  # B

    press, release = published(publish)
    assert press.buttons == [0, 1]
    assert release.buttons == [0, 0]
    assert press.axes == pytest.approx([0.35])
    assert press.frame_id == release.frame_id == "esp32_gesture"


def test_repeated_advertisements_publish_once(module: DemoEsp32Gesture, mocker) -> None:
    publish = mocker.patch.object(module.gesture_joy, "publish")

    module._on_payload(bytes([0, 0, 2, 20, 1]), now=0.0)
    for seq in range(5):
        module._on_payload(bytes([0, seq, 1, 20, 2]), now=0.1 + seq / 10)

    assert [msg.buttons for msg in published(publish)] == [[1, 0], [0, 0]]


def test_malformed_payload_publishes_nothing(module: DemoEsp32Gesture, mocker) -> None:
    publish = mocker.patch.object(module.gesture_joy, "publish")
    module._on_payload(bytes(3), now=0.0)
    publish.assert_not_called()


def test_other_boards_are_ignored(module: DemoEsp32Gesture, mocker) -> None:
    on_payload = mocker.patch.object(module, "_on_payload")
    other = mocker.Mock(address="AA:BB:CC:DD:EE:FF")
    module._on_advertisement(other, mocker.Mock(manufacturer_data={0xFFFF: bytes(5)}))
    on_payload.assert_not_called()


def test_start_requires_an_address() -> None:
    module = DemoEsp32Gesture()
    try:
        with pytest.raises(ValueError):
            module.start()
    finally:
        module.stop()


def test_advertisement_without_manufacturer_data_is_ignored(
    module: DemoEsp32Gesture, mocker
) -> None:
    on_payload = mocker.patch.object(module, "_on_payload")
    board = mocker.Mock(address="AA:BB:CC:DD:EE:01")
    module._on_advertisement(board, mocker.Mock(manufacturer_data={}))
    on_payload.assert_not_called()


def test_press_is_held_until_the_release(mocker) -> None:
    module = DemoEsp32Gesture(address="aa:bb:cc:dd:ee:01", press_hold_s=60)
    publish = mocker.patch.object(module.gesture_joy, "publish")
    try:
        module._on_payload(bytes([0, 0, 1, 20, 1]), now=0.0)  # baseline
        module._on_payload(bytes([0, 1, 2, 20, 2]), now=0.1)  # B, release pending
        assert [msg.buttons for msg in published(publish)] == [[0, 1]]

        module._on_payload(bytes([0, 2, 1, 20, 3]), now=0.2)  # A releases B first
        assert [msg.buttons for msg in published(publish)] == [[0, 1], [0, 0], [1, 0]]
    finally:
        module.stop()  # stop sends the last pending release
    assert [msg.buttons for msg in published(publish)][-1] == [0, 0]


def test_scanner_failure_is_retried(module: DemoEsp32Gesture, mocker) -> None:
    attempts = []

    async def listen() -> None:
        attempts.append(1)
        if len(attempts) == 1:
            raise RuntimeError("no Bluetooth adapter")

    mocker.patch.object(module, "_listen", side_effect=listen)
    mocker.patch.object(module._stop_event, "wait", return_value=False)
    module._run()
    assert len(attempts) == 2


def test_no_tap_is_published_once_stopping(mocker) -> None:
    module = DemoEsp32Gesture(address="aa:bb:cc:dd:ee:01", press_hold_s=60)
    publish = mocker.patch.object(module.gesture_joy, "publish")
    module._on_payload(bytes([0, 0, 1, 20, 1]), now=0.0)  # baseline
    module.stop()
    module._on_payload(bytes([0, 1, 2, 20, 2]), now=0.1)  # a scan callback still running
    publish.assert_not_called()
    assert module._release_timer is None


def test_stale_timer_does_not_release_a_newer_tap(mocker) -> None:
    module = DemoEsp32Gesture(address="aa:bb:cc:dd:ee:01", press_hold_s=60)
    publish = mocker.patch.object(module.gesture_joy, "publish")
    try:
        module._on_payload(bytes([0, 0, 1, 20, 1]), now=0.0)  # baseline
        module._on_payload(bytes([0, 1, 2, 20, 2]), now=0.1)  # B
        stale = module._release_timer
        module._on_payload(bytes([0, 2, 1, 20, 3]), now=0.2)  # A replaces B's timer
        assert stale is not None
        module._release_after_hold(stale)  # B's timer fires late
        assert [msg.buttons for msg in published(publish)] == [[0, 1], [0, 0], [1, 0]]
    finally:
        module.stop()


def test_release_is_stamped_when_sent(mocker) -> None:
    module = DemoEsp32Gesture(address="aa:bb:cc:dd:ee:01", press_hold_s=60)
    publish = mocker.patch.object(module.gesture_joy, "publish")
    clock = 100.0
    mocker.patch("dimos.msgs.sensor_msgs.Joy.time.time", side_effect=lambda: clock)
    try:
        module._on_payload(bytes([0, 0, 1, 20, 1]), now=0.0)  # baseline
        module._on_payload(bytes([0, 1, 2, 35, 2]), now=0.1)  # B pressed at t=100.0
        timer = module._release_timer
        assert timer is not None
        clock = 100.5
        module._release_after_hold(timer)  # B released at t=100.5
    finally:
        module.stop()

    press, release = published(publish)
    assert press.ts == 100.0
    assert release.ts == 100.5
    assert release.axes == pytest.approx([0.35])
