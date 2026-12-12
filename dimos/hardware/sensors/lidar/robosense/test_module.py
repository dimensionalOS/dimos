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

"""The python config and the rust struct/registry agree field for field."""

import json
from pathlib import Path
import sys

from pydantic import ValidationError
import pytest

# Its config checks its frames against its USD.
pytest.importorskip("pxr")

if sys.version_info >= (3, 11):
    import tomllib
else:
    import tomli as tomllib

from http.server import BaseHTTPRequestHandler, HTTPServer
import threading
from types import SimpleNamespace

from dimos.core.native_module import NativeModuleConfig
from dimos.hardware.hardware_module import HardwareModuleConfig
from dimos.hardware.sensors.lidar.robosense.module import (
    PYTHON_ONLY_FIELDS,
    Airy,
    AiryConfig,
    _resolved_host_ip,
    soft_reset,
)

_RUST_DIR = Path(__file__).parent / "rust"


def _wire_fields() -> set[str]:
    # A HardwareModule's USD and frames cross in the launch's tf and hardware sections, not its config.
    return (
        set(AiryConfig.model_fields)
        - set(NativeModuleConfig.model_fields)
        - set(HardwareModuleConfig.model_fields)
        - PYTHON_ONLY_FIELDS
    )


def test_config_dict_is_the_wire_config() -> None:
    # The launch line leaves out what the tf and hardware sections carry.
    wire = {
        k: v
        for k, v in AiryConfig().to_config_dict().items()
        if k not in Airy._launch_section_fields()
    }
    assert set(wire) == _wire_fields()
    # Nones cross as nulls, never as missing keys.
    for key in ("group", "host_ip", "lidar_ip", "recv_buffer_bytes"):
        assert wire[key] is None
    assert wire["no_scan_reboot_s"] > 0 and wire["reboot_max_attempts"] > 0
    assert json.loads(json.dumps(wire)) == wire


def test_rust_struct_has_every_config_key() -> None:
    src = (_RUST_DIR / "src" / "module.rs").read_text()
    struct = src.split("pub struct Config {", 1)[1].split("\n}", 1)[0]
    declared = {
        line.split(":")[0].strip()
        for line in struct.splitlines()
        if ": " in line and not line.strip().startswith(("//", "#"))
    }
    assert declared == _wire_fields()


@pytest.mark.parametrize("field", ["decimate_points", "decimate_scans", "scan_queue", "imu_queue"])
def test_counts_must_be_positive(field: str) -> None:
    with pytest.raises(ValidationError):
        AiryConfig(**{field: 0})


def test_host_ip_resolution(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(
        "dimos.hardware.sensors.lidar.robosense.module.resolve_host_ip",
        lambda lidar_ip, host_ip, label: "10.21.33.103",
    )
    assert _resolved_host_ip(AiryConfig(host_ip="10.0.0.9", lidar_ip="10.21.33.201")) == "10.0.0.9"
    assert _resolved_host_ip(AiryConfig(lidar_ip="10.21.33.201")) == "10.21.33.103"
    assert _resolved_host_ip(AiryConfig()) is None


def test_ports_match_registry() -> None:
    def ports(cls: type) -> set[str]:
        return {
            name
            for name, hint in cls.__annotations__.items()
            if getattr(hint, "__origin__", None) is not None
            or str(hint).startswith(("Out[", "In["))
        } - {"config"}

    manifest = tomllib.loads((_RUST_DIR / "Cargo.toml").read_text())
    registry = manifest["package"]["metadata"]["dimos"]["module"]["airy"]
    assert set(registry["outputs"]) | set(registry.get("inputs", {})) == ports(Airy)


@pytest.mark.parametrize(
    "field", ["no_scan_reboot_s", "startup_grace_s", "reboot_backoff_s", "reboot_max_attempts"]
)
def test_watchdog_settings_not_negative(field: str) -> None:
    with pytest.raises(ValidationError):
        AiryConfig(**{field: -1})


def _fake_lidar(status: int) -> tuple[HTTPServer, list[str]]:
    """A local stand-in for the Airy's web server that records each request line."""
    seen: list[str] = []

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self) -> None:
            seen.append(f"{self.command} {self.path} {self.headers.get('Content-Length')}")
            self.send_response(status)
            self.end_headers()

        def log_message(self, *args: object) -> None:
            pass

    server = HTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=server.handle_request, daemon=True).start()
    return server, seen


def test_soft_reset_posts_to_the_lidar() -> None:
    server, seen = _fake_lidar(200)
    soft_reset(f"127.0.0.1:{server.server_address[1]}", timeout_s=3.0)
    server.server_close()
    assert seen == ["POST /soft_reset 0"]


def test_soft_reset_raises_on_an_error_status() -> None:
    server, _ = _fake_lidar(404)
    with pytest.raises(OSError):
        soft_reset(f"127.0.0.1:{server.server_address[1]}", timeout_s=3.0)
    server.server_close()


def test_reboot_needs_lidar_ip() -> None:
    # reboot reads only self.config, so a stand-in holding a config is enough
    with pytest.raises(ValueError):
        Airy.reboot(SimpleNamespace(config=AiryConfig()))  # type: ignore[arg-type]


def test_frame_id_is_refused() -> None:
    with pytest.raises(ValidationError, match="tf_frames_local"):
        AiryConfig(frame_id="front_lidar")
