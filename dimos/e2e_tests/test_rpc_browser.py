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

"""Module RPC from a real page: the same calls on a local relay, a LAN relay
and a hosted relay, in Chromium and Firefox.

Every call is `session.call(...)` of the built SDK in the browser, through a
real relay and bridge to a module in a coordinator's worker and back. The
stacks differ only in where the relay is and how the page gets its session:

- local: `dimos run --local-relay --rpc-local`. The relay is on loopback,
  serves web/examples/rpc, and every RPC but the lifecycle methods is callable
  with no declarations.
- lan: the LAN recipe of docs/web/relay_hosting.md. The relay binds this
  machine's LAN address with a certificate of its own and an auth file. The
  robot dials that address with the relay's CA and its key, the browser
  opens it with a viewer token, and only the declared methods are callable.
- hosted: the relay binds every interface, as on a server, with a
  certificate and an auth file. The robot declares its methods and also
  passes --rpc-local, which such a relay must not honour.

- public (opt-in): like hosted, with a certificate a public authority signed
  for a name of this machine. The robot checks the relay against the system
  trust store, and both browsers run as installed: no launch options, and
  certificate errors are errors.

No public authority signs a certificate for a test machine, so the lan and
hosted relays serve a private one, and each browser gets the setting the
hosting guide names for that. The public stack runs when
DIMOS_TEST_PUBLIC_RELAY names such a certificate, as
"<host>,<fullchain.pem>,<key.pem>". The page code is the same on all of them.

Marked web_browser: excluded from the default suite (needs the
`browser-tests` dependency group, Playwright browsers, and built web dists).
Locally:
`uv run --group browser-tests pytest -m web_browser dimos/e2e_tests/test_rpc_browser.py`.
"""

import base64
from collections.abc import Iterator
from dataclasses import dataclass, field
import hashlib
import json
import os
from pathlib import Path
import socket
from typing import Any

from cryptography import x509
from cryptography.hazmat.primitives import serialization
import numpy as np
import pytest

from dimos.core.coordination.blueprints import autoconnect
from dimos.core.coordination.coordinator_rpc import CoordinatorRPC
from dimos.core.coordination.module_coordinator import ModuleCoordinator
from dimos.core.core import rpc
from dimos.core.module import Module
from dimos.msgs.sensor_msgs.Image import Image, ImageFormat
from dimos.web.relay_bridge.e2e_support import self_signed_cert
from dimos.web.relay_bridge.locate import find_web_dir
from dimos.web.relay_bridge.relay_bridge_module import RelayBridgeModule
from dimos.web.relay_bridge.relay_process import RelayProcess, ensure_web_dist

pytest.importorskip("playwright")

from playwright.sync_api import Page, sync_playwright

pytestmark = pytest.mark.web_browser

ROBOT_ID = "rpc-browser"
ROBOT_KEY = "robot-key-e2e-0123456789abcdef"
VIEWER_TOKEN = "viewer-token-e2e-0123456789abcdef"
WIDTH, HEIGHT = 1920, 1080
PIXEL_BYTES = WIDTH * HEIGHT * 3
DECLARED = ("RpcCamera.echo", "RpcCamera.frame", "RpcCamera.darkest_row", "RpcCamera.fail")
PUBLIC_RELAY = os.environ.get("DIMOS_TEST_PUBLIC_RELAY", "")
STACKS = ["local", "lan", "hosted", *(["public"] if PUBLIC_RELAY else [])]


class RpcCamera(Module):
    @rpc
    def frame(self, shade: int) -> Image:
        """A 1080p RGB image whose every byte is `shade`."""
        pixels = np.full((HEIGHT, WIDTH, 3), shade, dtype=np.uint8)
        return Image(pixels, ImageFormat.RGB, "cam", 1.5)

    @rpc
    def darkest_row(self, image: Image) -> dict[str, int]:
        rows = image.data.reshape(image.height, -1).sum(axis=1)
        return {"row": int(rows.argmin()), "sum": int(rows.min()), "bytes": image.data.nbytes}

    @rpc
    def echo(self, value: Any) -> Any:
        return value

    @rpc
    def fail(self) -> None:
        raise RuntimeError("lens cap is on")


@dataclass
class Stack:
    """One running robot and relay, and how a browser reaches it."""

    kind: str
    url: str
    # connect() options of the page, as JavaScript.
    connect: str
    # Playwright launch options per browser. None: the browser runs as installed.
    launch: dict[str, dict[str, Any]] = field(default_factory=dict)


def _lan_address() -> str:
    """This machine's address on its network, or loopback when it has none."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        try:
            probe.connect(("192.0.2.1", 9))  # no packet is sent: this only picks a route
        except OSError:
            return "127.0.0.1"
        address: str = probe.getsockname()[0]
        return address


def _start(bridge_config: dict[str, Any], *, rpc_local: bool) -> ModuleCoordinator:
    bridge = RelayBridgeModule.blueprint(open_browser=False, robot_id=ROBOT_ID, **bridge_config)
    blueprint = autoconnect(RpcCamera.blueprint(), bridge).solidify()
    coordinator = ModuleCoordinator.build(
        blueprint.global_config(n_workers=2, viewer="none", rpc_local=rpc_local)
    )
    coordinator.start_rpc_service()
    # The service starts its handler thread on the first request. Asked here,
    # that thread belongs to the fixture and not to the first test that calls.
    CoordinatorRPC.connect(timeout=5.0).stop()
    return coordinator


def _private_certificate_settings(cert: Path) -> dict[str, dict[str, Any]]:
    """What the hosting guide tells an operator whose relay has a private certificate."""
    public_key = x509.load_pem_x509_certificate(cert.read_bytes()).public_key()
    spki = public_key.public_bytes(
        serialization.Encoding.DER, serialization.PublicFormat.SubjectPublicKeyInfo
    )
    pin = base64.b64encode(hashlib.sha256(spki).digest()).decode()
    return {
        "chromium": {
            "args": [
                "--webtransport-developer-mode",
                f"--ignore-certificate-errors-spki-list={pin}",
            ]
        },
        "firefox": {
            "firefox_user_prefs": {"network.http.http3.disable_when_third_party_roots_found": False}
        },
    }


@pytest.fixture(scope="module", params=STACKS)
def stack(
    request: pytest.FixtureRequest, tmp_path_factory: pytest.TempPathFactory
) -> Iterator[Stack]:
    kind: str = request.param
    if kind == "local":
        # Builds the web dists if stale, spawns the relay, registers.
        serve_dir = str(find_web_dir() / "examples" / "rpc")
        coordinator = _start({"local_port": 0, "serve_dir": serve_dir}, rpc_local=True)
        try:
            url = coordinator.get_instance(RelayBridgeModule).relay_endpoint()["url"]
            yield Stack(kind, url, "{}")
        finally:
            coordinator.stop()
        return

    ensure_web_dist(find_web_dir())
    directory = tmp_path_factory.mktemp(kind)
    auth_file = directory / "auth.json"
    auth_file.write_text(
        json.dumps({"robots": {ROBOT_ID: ROBOT_KEY}, "viewers": {"tester": VIEWER_TOKEN}})
    )
    launch: dict[str, dict[str, Any]] = {}
    if kind == "public":
        name, cert_path, key_path = PUBLIC_RELAY.split(",")
        cert, key = Path(cert_path), Path(key_path)
    else:
        name = _lan_address()
        cert, key = self_signed_cert(directory, sorted({"127.0.0.1", name}))
        launch = _private_certificate_settings(cert)
    host = name if kind == "lan" else "0.0.0.0"
    with RelayProcess(host=host, cert=cert, key=key, auth_file=auth_file) as ready:
        url = f"https://{name}:{ready.http_port}/"
        # lan and public: the robot reaches the relay by the name the browser uses.
        # hosted: the robot dials it on loopback, so its own check lets
        # --rpc-local pass, and the relay, bound to every interface, must refuse it.
        config: dict[str, Any] = {
            "relay_url": ready.open_url if kind == "hosted" else url,
            "relay_key": ROBOT_KEY,
            "web_build": False,
            "rpcs": DECLARED,
        }
        if kind != "public":
            config["relay_ca"] = str(cert)
        coordinator = _start(config, rpc_local=kind == "hosted")
        try:
            yield Stack(kind, url, json.dumps({"token": VIEWER_TOKEN}), launch)
        finally:
            coordinator.stop()


@pytest.fixture(params=["chromium", "firefox"])
def page(request: pytest.FixtureRequest, playwright_browsers: None, stack: Stack) -> Iterator[Page]:
    """A page whose `session` watches the robot. Everything after is the same code."""
    with sync_playwright() as p:
        browser = getattr(p, request.param).launch(**stack.launch.get(request.param, {}))
        try:
            # Only a private certificate is waved through, as its operator would.
            page = browser.new_context(ignore_https_errors=bool(stack.launch)).new_page()
            page.goto(stack.url)
            page.evaluate(
                f"""async () => {{
                  const {{ connect }} = await import("/sdk.js");
                  globalThis.session = connect({stack.connect});
                }}"""
            )
            page.wait_for_function(
                "session.status.get().manifest !== null", timeout=120_000, polling=100
            )
            yield page
        finally:
            browser.close()


# Runs in the page: what a call rejected with, as plain data.
OUTCOME = """
const outcome = (promise) => promise.then(
  () => "resolved",
  (e) => [e.name, e.outcome, e.code, e.message],
);
"""


def test_calls_return_and_errors_say_if_the_method_ran(page: Page) -> None:
    result = page.evaluate(
        f"""async () => {{
          {OUTCOME}
          return {{
            named: await session.call("RpcCamera.echo", {{ value: {{ x: 1.5, list: [1, "a", null] }} }}),
            positional: await session.call("RpcCamera.echo", [7]),
            rejected: await outcome(session.call("RpcCamera.darkest_row", {{ image: 5 }})),
            failed: await outcome(session.call("RpcCamera.fail")),
          }};
        }}"""
    )
    assert result == {
        "named": {"x": 1.5, "list": [1, "a", None]},
        "positional": 7,
        "rejected": [
            "RpcError",
            "rejected",
            "bad_argument",
            "bad_argument: image: expected an object, got an integer",
        ],
        "failed": ["RpcError", "failed", "exception", "exception: RuntimeError: lens cap is on"],
    }


def test_access_follows_the_relay(page: Page, stack: Stack) -> None:
    result = page.evaluate(
        f"""async () => {{
          {OUTCOME}
          return {{
            lifecycle: await outcome(session.call("RpcCamera.build")),
            other: await outcome(session.call("RelayBridgeModule.relay_endpoint")),
            listing: await outcome(session.call("Coordinator.list_modules")),
            missing: (await outcome(session.call("Lidar.scan"))).slice(1, 3),
          }};
        }}"""
    )
    # No page may call a lifecycle method, whatever the robot lets it call.
    assert result["lifecycle"][:3] == ["RpcError", "rejected", "not_allowed"]
    if stack.kind == "local":
        # --rpc-local: every other RPC of every module.
        assert "lifecycle method" in result.pop("lifecycle")[3]
        assert result == {
            "other": "resolved",
            "listing": "resolved",
            "missing": ["rejected", "unknown_module"],
        }
    else:
        # Only the declared methods, also where the robot passed --rpc-local.
        refused = "does not let pages call"
        assert refused in result["lifecycle"][3]
        assert result["other"][:3] == ["RpcError", "rejected", "not_allowed"]
        assert result["listing"][:3] == ["RpcError", "rejected", "not_allowed"]
        assert result["missing"] == ["rejected", "not_allowed"]


def test_an_image_is_bytes_in_the_page_and_goes_into_the_next_call(page: Page) -> None:
    result = page.evaluate(
        """async () => {
          const image = await session.call("RpcCamera.frame", { shade: 9 });
          const seen = {
            bytes: image.data instanceof Uint8Array,
            length: image.data.length,
            size: [image.width, image.height, image.encoding],
            shade: image.data[image.data.length - 1],
          };
          // Darken row 3 in place, then hand the same object to another call.
          image.data.subarray(3 * image.step, 4 * image.step).fill(0);
          return { ...seen, darkest: await session.call("RpcCamera.darkest_row", { image }) };
        }"""
    )
    assert result == {
        "bytes": True,
        "length": PIXEL_BYTES,
        "size": [WIDTH, HEIGHT, "rgb8"],
        "shade": 9,
        "darkest": {"row": 3, "sum": 0, "bytes": PIXEL_BYTES},
    }


def test_hundreds_of_calls_and_the_largest_body(page: Page) -> None:
    result = page.evaluate(
        """async () => {
          let inOrder = 0;
          for (let i = 0; i < 300; i++) {
            if ((await session.call("RpcCamera.echo", [i])) === i) inOrder++;
          }
          const burst = await Promise.all(
            Array.from({ length: 200 }, (_, i) => session.call("RpcCamera.echo", [i])),
          );
          // 16 MiB less the few bytes of CBOR around it, there and back.
          const big = new Uint8Array(16 * 1024 * 1024 - 32).fill(5);
          const back = await session.call("RpcCamera.echo", { value: big });
          return {
            inOrder,
            burst: burst.filter((value, i) => value === i).length,
            back: [back instanceof Uint8Array, back.length, back[0], back[back.length - 1]],
          };
        }"""
    )
    assert result == {
        "inOrder": 300,
        "burst": 200,
        "back": [True, 16 * 1024 * 1024 - 32, 5, 5],
    }


@pytest.mark.parametrize("stack", ["local"], indirect=True)
def test_the_example_page_calls_a_method(stack: Stack, playwright_browsers: None) -> None:
    # Only a local relay serves a directory of your own.
    with sync_playwright() as p:
        browser = p.chromium.launch()
        try:
            page = browser.new_page()
            page.goto(stack.url)
            page.locator("#status").get_by_text(ROBOT_ID).wait_for(timeout=120_000)
            page.fill("#method", "RpcCamera.echo")
            page.fill("#args", '{"value": [1, 2.5, "three"]}')
            page.click("#call")
            page.locator("#log").get_by_text('"three"').wait_for(timeout=15_000)
        finally:
            browser.close()
