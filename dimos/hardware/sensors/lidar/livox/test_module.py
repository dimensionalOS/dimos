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

"""The python config and the rust struct agree field for field."""

import json
from pathlib import Path

from pydantic import ValidationError
import pytest

from dimos.core.native_module import NativeModuleConfig
from dimos.hardware.hardware_module import HardwareModuleConfig
from dimos.hardware.sensors.lidar.livox.module import Mid360, Mid360Config, _resolved_host_ip

_RUST_SRC = Path(__file__).parent / "rust" / "src"


def _wire_fields() -> set[str]:
    # A HardwareModule's USD and frames cross in the launch's tf and hardware sections, not its config.
    return (
        set(Mid360Config.model_fields)
        - set(NativeModuleConfig.model_fields)
        - set(HardwareModuleConfig.model_fields)
    )


def test_config_dict_is_the_wire_config() -> None:
    config = Mid360Config(host_ip=None, pcap=None, replay_rate=None, multicast_ip=None)
    # The launch line leaves out what the tf and hardware sections carry.
    wire = {
        k: v for k, v in config.to_config_dict().items() if k not in Mid360._launch_section_fields()
    }
    assert set(wire) == _wire_fields()
    # Nones cross as nulls, never as missing keys.
    assert wire["host_ip"] is None
    assert wire["lidar_ip"] is None
    assert wire["pcap"] is None
    assert wire["replay_rate"] is None
    assert wire["multicast_ip"] is None
    assert json.loads(json.dumps(wire)) == wire


def test_rust_struct_has_every_config_key() -> None:
    src = (_RUST_SRC / "module.rs").read_text()
    struct = src.split("struct Config {", 1)[1].split("}", 1)[0]
    declared = {
        line.split(":")[0].strip()
        for line in struct.splitlines()
        if ": " in line and not line.strip().startswith("//")
    }
    assert declared == _wire_fields()


def test_empty_pcap_is_rejected() -> None:
    with pytest.raises(ValidationError, match="DIMOS_MID360_PCAP"):
        Mid360Config(pcap="")


def test_frame_id_is_refused() -> None:
    with pytest.raises(ValidationError, match="tf_frames_local"):
        Mid360Config(frame_id="mid360_link")


def test_pcap_mode_skips_host_ip_resolution(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(
        "dimos.hardware.sensors.lidar.livox.module.resolve_host_ip",
        lambda lidar_ip, host_ip, label: "10.0.0.1",
    )
    assert _resolved_host_ip(Mid360Config(pcap="capture.pcap", host_ip=None)) is None
    assert _resolved_host_ip(Mid360Config(host_ip=None, lidar_ip="10.0.0.2")) == "10.0.0.1"


@pytest.mark.parametrize("lidar_ip", [None, ""])
def test_live_mode_requires_lidar_ip(lidar_ip: str | None) -> None:
    with pytest.raises(RuntimeError, match="MID360__LIDAR_IP"):
        _resolved_host_ip(Mid360Config(lidar_ip=lidar_ip))
