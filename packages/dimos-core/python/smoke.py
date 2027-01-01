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

"""Smoke test of an installed dimos-core.

bin/check-packages runs it in an environment that holds only the wheel and what it declares.
"""

from pathlib import Path
import subprocess
import sys

from dimos.constants import RECORDINGS_DIR
from dimos.memory.cli.dataset import open_store

DIMOS = Path(sys.executable).with_name("dimos")
# The streams of the default recording, 8a19846a0adf5755815fd039492c0255/go2_short.
STREAMS = {"color_image", "color_image_embedded", "lidar", "odom"}
# A run takes about 10 s, and the first one downloads the recording. A replay that cannot
# read its recording never ends.
RUN_TIMEOUT = 300


def record(*options: str) -> Path:
    """Replay a recording next to a second module and record what it publishes."""
    before = set(RECORDINGS_DIR.glob("*/memory.db"))
    command = [DIMOS, "--viewer", "none", "--record", "sqlite", "run", "replay", "memory-module"]
    run = subprocess.Popen([*command, "--exit-on-end", "true", *options])
    try:
        code = run.wait(RUN_TIMEOUT)
    except subprocess.TimeoutExpired:
        # dimos stops its workers before it exits.
        run.terminate()
        run.wait()
        raise
    assert code == 0, f"dimos exited with {code}"
    (recording,) = set(RECORDINGS_DIR.glob("*/memory.db")) - before
    store = open_store(recording)
    store.start()
    try:
        messages = {name: store.stream(name).count() for name in store.list_streams()}
    finally:
        store.stop()
    print(f"{recording}: {messages}")
    missing = {name for name in STREAMS if not messages.get(name)}
    assert not missing, f"no messages of {sorted(missing)}"
    return recording


if __name__ == "__main__":
    subprocess.run([DIMOS, "--help"], check=True, stdout=subprocess.DEVNULL)
    blueprints = subprocess.run([DIMOS, "list"], check=True, stdout=subprocess.PIPE, text=True)
    assert "replay" in blueprints.stdout.split()
    # The default recording was made before the split. A few seconds of it are enough.
    first = record("--duration", "5")
    record("--replay-db", str(first))
