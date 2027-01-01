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

"""Run Python as on a machine with no audio server, for the tests of code that loads sounddevice."""

import os
from pathlib import Path
import subprocess
import sys

_SOUNDDEVICE = """
from unittest.mock import Mock

class PortAudioError(Exception):
    pass

server_running = False
_initialized = 0

def _initialize():
    global _initialized
    if not server_running:
        raise PortAudioError("PulseAudio_Initialize: Can't connect to server")
    _initialized += 1

def query_devices():
    return ["speaker"] if _initialized else []

class OutputStream:
    start = Mock()
    write = Mock()
    stop = Mock()
    close = Mock()

    def __init__(self, **kwargs):
        if not _initialized:
            raise PortAudioError("Error querying device -1")

_initialize()
"""


def run_headless(code: str, folder: Path) -> str:
    """What `code` prints. Its sounddevice is a stand-in, written to `folder`, without a server."""
    (folder / "sounddevice.py").write_text(_SOUNDDEVICE)
    result = subprocess.run(
        [sys.executable, "-c", code],
        env={**os.environ, "PYTHONPATH": str(folder), "DIMOS_LOG_LEVEL": "INFO"},
        capture_output=True,
        text=True,
        timeout=120,
    )
    assert result.returncode == 0, result.stderr
    return result.stdout
