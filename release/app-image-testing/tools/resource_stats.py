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

"""Reads the resource statistics that a run with --dtop publishes. Run it inside the VM.

It subscribes the way dtop does, waits for three messages and prints the modules they
name. Then PASS or FAIL. The exit code is 0 on PASS.
"""

import sys
import threading
from typing import Any

from dimos.core.resource_monitor.logger import RESOURCE_STATS_TOPIC
from dimos.core.transport_factory import make_transport


def main() -> None:
    got: list[dict[str, Any]] = []
    enough = threading.Event()

    def on_msg(msg: dict[str, Any]) -> None:
        got.append(msg)
        if len(got) >= 3:
            enough.set()

    transport = make_transport(RESOURCE_STATS_TOPIC)
    transport.subscribe(on_msg)
    transport.start()
    enough.wait(30)
    transport.stop()

    alive = bool(got) and got[-1]["coordinator"]["alive"]
    modules = sorted(m for w in got[-1]["workers"] for m in w["modules"]) if got else []
    print(f"messages={len(got)} coordinator_alive={alive}")
    print("modules " + " ".join(modules))
    ok = len(got) >= 3 and alive
    print("PASS" if ok else "FAIL")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
