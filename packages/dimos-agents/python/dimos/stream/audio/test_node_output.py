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

from pathlib import Path

import numpy as np
import pytest
import reactivex as rx

from dimos.stream.audio.base import AudioEvent
from dimos.stream.audio.node_output import SounddeviceAudioOutput
from dimos.utils.testing.headless_audio import run_headless


@pytest.fixture
def sound_device():
    out = SounddeviceAudioOutput()
    yield out
    out.stop()


def test_consume_audio_survives_missing_device(mocker, sound_device) -> None:
    open_stream = mocker.patch(
        "dimos.stream.audio.node_output.sd.OutputStream",
        side_effect=Exception("Error querying device -1"),
    )

    frame = AudioEvent(np.zeros((16, 1), dtype=np.float32), sample_rate=16000, timestamp=0)
    sound_device.consume_audio(rx.just(frame))

    open_stream.assert_called_once()
    assert sound_device._stream is None
    assert not sound_device._running.is_set()
    assert sound_device._subscription is not None


def test_headless_import_is_quiet(tmp_path: Path) -> None:
    code = "import dimos.stream.audio.node_output, sounddevice; sounddevice.OutputStream"
    assert run_headless(code, tmp_path) == ""


def test_playback_recovers_when_audio_server_starts(tmp_path: Path) -> None:
    run_headless(
        """
from unittest.mock import patch

import numpy as np
from reactivex.subject import Subject

from dimos.stream.audio.base import AudioEvent
from dimos.stream.audio.node_output import SounddeviceAudioOutput
import sounddevice

events = Subject()
frame = AudioEvent(np.ones((16, 1), dtype=np.float32), sample_rate=16000, timestamp=0)
output = SounddeviceAudioOutput()
try:
    output.consume_audio(events)
    with patch("dimos.stream.audio.node_output.monotonic", return_value=10) as clock:
        events.on_next(frame)
        sounddevice.OutputStream.write.assert_not_called()

        sounddevice.server_running = True
        clock.return_value = 20
        events.on_next(frame)
    sounddevice.OutputStream.write.assert_called_once_with(frame.data)
finally:
    output.stop()
""",
        tmp_path,
    )
