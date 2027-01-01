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

"""Smoke test of an installed dimos-teleop.

bin/check-packages runs it in an environment that holds only the wheel and what it declares.
"""

from importlib.util import find_spec
import time

import requests

from dimos.constants import STATE_DIR
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.teleop.webxr.extensions import ArmTeleopModule
from dimos.teleop.webxr.module import WebXRTeleopModule

PORT = 18443
URL = f"https://127.0.0.1:{PORT}"
# What the page loads. A wheel without one of them serves a page that cannot start.
FILES = ("/teleop", "/static/teleop.js", "/static/teleop.css", "/static/webxr_body.mjs")
TIMEOUT = 30


def get(path: str) -> requests.Response:
    # The certificate is made on the first start and signed by nobody.
    return requests.get(URL + path, verify=False, timeout=5)


if __name__ == "__main__":
    # The arm module sends poses and joint commands. It plans nothing.
    assert ArmTeleopModule.__name__ == "ArmTeleopModule"
    assert find_spec("dimos.registry.manipulation") is None

    coordinator = ModuleCoordinator.build(WebXRTeleopModule.blueprint(server_port=PORT))
    try:
        deadline = time.monotonic() + TIMEOUT
        while True:
            try:
                page = get(FILES[0])
                break
            except requests.ConnectionError:
                if time.monotonic() > deadline:
                    raise
                time.sleep(0.2)
        assert "<html" in page.text.lower()
        for path in FILES:
            assert get(path).status_code == 200, path
    finally:
        coordinator.stop()

    # Outside a checkout the certificate is in the state folder of the user.
    certificate = STATE_DIR / "assets" / "teleop_certs" / "cert.pem"
    assert certificate.exists(), certificate
    print(f"{len(FILES)} files served over HTTPS, certificate at {certificate}")
