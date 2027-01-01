# Copyright 2026-2027 Dimensional Inc.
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

from dimos.utils.testing.headless_audio import run_headless


def test_headless_import_is_quiet(tmp_path: Path) -> None:
    code = "import dimos.stream.audio.sounddevice_loader, sounddevice; sounddevice.OutputStream"
    assert run_headless(code, tmp_path) == ""


def test_cached_sounddevice_discovers_late_output_device(tmp_path: Path) -> None:
    run_headless(
        """
import dimos.stream.audio.sounddevice_loader
import sounddevice
from sounddevice import OutputStream, query_devices

sounddevice.server_running = True
assert query_devices() == ["speaker"]
OutputStream().close()
""",
        tmp_path,
    )
