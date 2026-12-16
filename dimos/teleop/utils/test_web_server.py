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

import socket
from types import SimpleNamespace

from fastapi.testclient import TestClient
import pytest

from dimos.teleop.utils.web_server import TeleopWebServer


@pytest.mark.parametrize(
    ("host", "expected"),
    [
        ("0.0.0.0", ["localhost", "192.168.1.2", "10.0.0.2"]),
        ("127.0.0.1", ["127.0.0.1"]),
        ("192.168.1.2", ["192.168.1.2"]),
        ("::1", ["[::1]"]),
        ("::", ["localhost", "[2001:db8::2]", "[fd00::2]"]),
        ("fd00::2", ["[fd00::2]"]),
    ],
)
def test_browser_urls_respect_bind_address_and_include_page(host, expected, mocker):
    mocker.patch(
        "dimos.utils.generic.psutil.net_if_addrs",
        return_value={
            "lo": [
                SimpleNamespace(family=socket.AF_INET, address="127.0.0.1"),
                SimpleNamespace(family=socket.AF_INET6, address="::1"),
            ],
            "eth0": [
                SimpleNamespace(family=socket.AF_INET, address="192.168.1.2"),
                SimpleNamespace(family=socket.AF_INET6, address="2001:db8::2"),
                SimpleNamespace(family=socket.AF_INET6, address="fd00::2"),
                SimpleNamespace(family=socket.AF_INET6, address="fe80::2%eth0"),
            ],
            "wlan0": [
                SimpleNamespace(family=socket.AF_INET, address="10.0.0.2"),
                SimpleNamespace(family=socket.AF_INET6, address="fd00::2"),
            ],
        },
    )
    server = TeleopWebServer(host=host, port=9443)

    assert server.get_urls("/teleop", ssl=True) == [
        f"https://{address}:9443/teleop" for address in expected
    ]


def test_server_has_no_api_docs_and_no_cross_origin_access():
    server = TeleopWebServer(port=9443)

    @server.app.get("/teleop/config")
    async def config() -> dict[str, str]:
        return {}

    with TestClient(server.app) as client:
        assert client.get("/docs").status_code == 404
        assert client.get("/openapi.json").status_code == 404
        response = client.get("/teleop/config", headers={"Origin": "https://evil.example"})

    assert response.status_code == 200
    assert "access-control-allow-origin" not in response.headers
