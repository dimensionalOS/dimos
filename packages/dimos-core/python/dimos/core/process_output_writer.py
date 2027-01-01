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

"""Drain one process's stdout and stderr, including the bytes queued when it crashes.

Runs as an isolated interpreter without importing DimOS. Only this process writes to the
file. Native code and children keep their end of the socket across file rotations.
"""

from contextlib import suppress
import os
import signal
import sys

_READ_SIZE = 64 * 1024


def rotate(fd: int, path: str, limit: int) -> None:
    """Keep the last segment in one backup, freeing space even on a full disk."""
    size = os.fstat(fd).st_size
    with suppress(OSError), open(f"{path}.1", "wb") as backup:
        for offset in range(max(0, size - limit), size, _READ_SIZE):
            backup.write(os.pread(fd, min(_READ_SIZE, size - offset), offset))
    os.ftruncate(fd, 0)


def drain(path: str, limit: int) -> None:
    # A sweep signals every process of a run. Keep draining until the last writer closes.
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    remaining = limit - os.fstat(1).st_size
    while data := os.read(0, min(_READ_SIZE, remaining if remaining > 0 else limit)):
        # A disk error loses this chunk. Retry a failed rotation on the next one.
        with suppress(OSError):
            if remaining <= 0:
                rotate(1, path, limit)
                remaining = limit
            remaining -= os.write(1, data)


if __name__ == "__main__":
    drain(sys.argv[1], int(sys.argv[2]))
