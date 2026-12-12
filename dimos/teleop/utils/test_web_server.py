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

import pytest

from dimos.teleop.phone.phone_teleop_module import PhoneTeleopModule
from dimos.teleop.utils.web_server import TeleopWebServer
from dimos.teleop.webxr.module import WebXRTeleopModule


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


@pytest.mark.parametrize("module_type", [WebXRTeleopModule, PhoneTeleopModule])
def test_server_exit_before_startup_prevents_control_loop(module_type, mocker):
    mocker.patch.object(TeleopWebServer, "_ensure_certs", return_value=(None, None))
    mocker.patch("uvicorn.Server.run", return_value=None)
    urls = mocker.patch.object(TeleopWebServer, "get_urls", return_value=[])
    module = module_type(server_port=9443)
    control = mocker.patch.object(module, "_start_control_loop")
    try:
        with pytest.raises(RuntimeError, match="9443"):
            module.start()
        urls.assert_not_called()
        control.assert_not_called()
    finally:
        module.stop()


def test_https_startup_timeout_requests_shutdown(tmp_path, mocker):
    server = TeleopWebServer(host="127.0.0.1", port=9443)
    mocker.patch.object(server, "_ensure_certs", return_value=(None, None))
    worker = mocker.patch("dimos.teleop.utils.web_server.threading").Thread.return_value
    worker.is_alive.return_value = True
    mocker.patch("dimos.teleop.utils.web_server.time").monotonic.side_effect = [0, 9, 10]

    with pytest.raises(TimeoutError, match="9443"):
        server.start_https("unready", tmp_path)

    assert server._server is not None and server._server.should_exit
