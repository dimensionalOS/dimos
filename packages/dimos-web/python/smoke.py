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

"""Smoke test of an installed dimos-web.

bin/check-packages runs it in an environment that holds only the wheel and what it declares.
It starts the relay that the wheel holds and fetches the cockpit and the SDK from it.
"""

from pathlib import Path

import requests

from dimos.web.cockpit import Video, cockpit
from dimos.web.relay_bridge import locate
from dimos.web.relay_bridge.relay_process import RelayProcess

RELAY = Path(locate.__file__).parent / "_relay_dist"
REQUIRED = (
    "deno.json",
    "deno.lock",
    "relay/main.ts",
    "shared/protocol.ts",
    "cockpit/dist/index.html",
    "sdk/deno.json",
    "sdk/dist/sdk.js",
)
# The first start on a machine downloads Deno and the libraries of the relay.
READY_TIMEOUT = 120.0
FETCH_TIMEOUT = 30


def fetch(url: str) -> requests.Response:
    response = requests.get(url, timeout=FETCH_TIMEOUT)
    response.raise_for_status()
    return response


if __name__ == "__main__":
    missing = [name for name in REQUIRED if not (RELAY / name).is_file()]
    assert not missing, f"the wheel does not hold {missing} in {RELAY}"
    tests = [p for p in RELAY.rglob("*") if p.name.endswith("_test.ts") or p.name == "testdata"]
    assert not tests, f"the wheel holds tests of the relay: {tests}"
    assert locate.find_web_dir() == RELAY.resolve(), locate.find_web_dir()

    with RelayProcess(timeout=READY_TIMEOUT) as relay:
        assert relay.cockpit, "the relay started without the cockpit of the wheel"
        base = f"http://127.0.0.1:{relay.http_port}"
        info = fetch(f"{base}/api/info").json()
        print(f"{base}/api/info: {info}")
        assert {"wtUrl", "certHash", "v"} <= info.keys()
        assert fetch(base).content == (RELAY / "cockpit/dist/index.html").read_bytes()
        sdk = fetch(f"{base}/sdk.js")
        assert sdk.content == (RELAY / "sdk/dist/sdk.js").read_bytes()
        # A page of another origin loads the SDK from the relay.
        assert sdk.headers.get("Access-Control-Allow-Origin") == "*"

    # The page of a blueprint compiles without a robot.
    page = cockpit(layout=Video("color_image"))
    print(f"cockpit(): {[atom.module.__name__ for atom in page.blueprints]}")
