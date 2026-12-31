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

import os
import signal
import socket
import subprocess
import sys

import psutil
import pytest

from dimos.e2e_tests.dimos_cli_call import DimosCliCall, _reap_group

pytestmark = pytest.mark.skipif(sys.platform != "linux", reason="relies on Linux bind semantics")

# Like a worker of `dimos`: it keeps its listening socket for a while after SIGTERM.
_WORKER = """
import signal, socket, time
stopping = []
signal.signal(signal.SIGTERM, lambda *_: stopping.append(True))
server = socket.create_server(("127.0.0.1", 0))
print(server.getsockname()[1], flush=True)
while not stopping:
    time.sleep(0.05)
time.sleep(1)
"""

_IGNORES_SIGTERM = """
import os, signal, time
signal.signal(signal.SIGTERM, signal.SIG_IGN)
print(os.getpid(), flush=True)
time.sleep(60)
"""


def _launch(child: str) -> subprocess.Popen[bytes]:
    """A main process that dies at once on SIGTERM, with `child` in its process group."""
    main = f"import subprocess, sys; subprocess.Popen([sys.executable, '-c', {child!r}]).wait()"
    return subprocess.Popen(
        [sys.executable, "-c", main], start_new_session=True, stdout=subprocess.PIPE
    )


def test_stop_waits_for_the_process_group_to_release_its_port() -> None:
    process = _launch(_WORKER)
    assert process.stdout is not None
    port = int(process.stdout.readline())
    call = DimosCliCall()
    call.process = process

    call.stop()

    process.stdout.close()
    # What the McpServer of the next test does with the same pinned port.
    with socket.socket() as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("127.0.0.1", port))


def test_reap_group_kills_what_still_runs_after_the_timeout() -> None:
    process = _launch(_IGNORES_SIGTERM)
    assert process.stdout is not None
    pid = int(process.stdout.readline())
    os.killpg(process.pid, signal.SIGTERM)
    process.wait(timeout=10)

    with pytest.warns(UserWarning, match="Killing them"):
        _reap_group(process.pid, 0.5)

    process.stdout.close()
    try:
        assert psutil.Process(pid).status() == psutil.STATUS_ZOMBIE
    except psutil.NoSuchProcess:
        pass
