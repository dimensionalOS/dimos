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

"""Fetches the WebXR teleop page of the running blueprint, as a headset's browser would.

    dimos bundle-exec python3 teleop_page.py

Reads https://127.0.0.1:8443/teleop (self-signed certificate), every file the page
links, and /teleop/config. Ends with "RESULT ok" (exit 0) or "RESULT failed ..." (exit 1).
"""

import re
import sys
from urllib.parse import urljoin

import requests
import urllib3

PAGE = "https://127.0.0.1:8443/teleop"


def main() -> int:
    # The certificate is self-signed, as the release check says.
    urllib3.disable_warnings(urllib3.exceptions.InsecureRequestWarning)
    failures = []
    page = requests.get(PAGE, verify=False, timeout=10)
    print(f"page status={page.status_code} bytes={len(page.content)}")
    if page.status_code != 200:
        failures.append(f"page status {page.status_code}")
    for link in re.findall(r'(?:src|href)="([^"]+)"', page.text):
        linked = requests.get(urljoin(PAGE, link), verify=False, timeout=10)
        print(f"linked {link} status={linked.status_code} bytes={len(linked.content)}")
        if linked.status_code != 200 or not linked.content:
            failures.append(f"{link} status {linked.status_code}")
    config = requests.get(f"{PAGE}/config", verify=False, timeout=10)
    modes = config.json().get("session_modes") if config.status_code == 200 else None
    print(f"config status={config.status_code} session_modes={modes}")
    if not modes:
        failures.append("no session modes in /teleop/config")
    if failures:
        print("RESULT failed: " + "; ".join(failures))
        return 1
    print("RESULT ok")
    return 0


if __name__ == "__main__":
    sys.exit(main())
