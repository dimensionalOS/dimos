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
from typing import Any

from pydantic import ValidationError
import pytest
from pytest_mock import MockerFixture

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.core.native_module import NativeModule, NativeModuleConfig
from dimos.hardware.sensors.lidar.livox.module import Mid360, Mid360Config
from dimos.hardware.sensors.lidar.virtual_mid360.module import VirtualMid360, VirtualMid360Config

_RUST_SRC = DIMOS_PROJECT_ROOT / "packages/dimos-hardware/crates/dimos-livox/src"


def _wire_fields() -> set[str]:
    own = set(Mid360Config.model_fields) - set(NativeModuleConfig.model_fields)
    return own | {"frame_id"}


def test_config_dict_is_the_wire_config() -> None:
    config = Mid360Config(host_ip=None, pcap=None, replay_rate=None, multicast_ip=None)
    wire = config.to_config_dict()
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


@pytest.mark.parametrize(
    ("config_type", "expected_annotation"),
    [(Mid360Config, str | None), (VirtualMid360Config, str)],
)
def test_native_replay_opens_caller_relative_capture(
    config_type: type[Mid360Config] | type[VirtualMid360Config],
    expected_annotation: Any,
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    # Keep field annotations plain for introspection/schema readers (no union-nested Annotated).
    assert config_type.model_fields["pcap"].annotation == expected_annotation
    monkeypatch.chdir(tmp_path)
    Path("capture.pcap").touch()
    config = config_type(pcap="capture.pcap", host_ip="127.0.0.1")
    driver_dir = tmp_path / "driver"
    driver_dir.mkdir()
    monkeypatch.chdir(driver_dir)
    assert Path(config.to_config_dict()["pcap"]).samefile(tmp_path / "capture.pcap")


@pytest.mark.parametrize("module_cls", [Mid360, VirtualMid360])
@pytest.mark.parametrize("phase", ["build", "start"])
def test_unavailable_capture_stops_before_preparation(
    tmp_path: Path,
    module_cls: type[Mid360] | type[VirtualMid360],
    phase: str,
    mocker: MockerFixture,
) -> None:
    path = tmp_path / "missing capture.pcap"
    module = module_cls(pcap=str(path), host_ip="127.0.0.1")
    native = mocker.patch.object(NativeModule, "_prepare_native", side_effect=AssertionError)
    sudo = mocker.patch.object(VirtualMid360, "_check_sudo", side_effect=AssertionError)
    network = mocker.patch.object(VirtualMid360, "_setup_virtual_nic", side_effect=AssertionError)
    # The controller can serialize this path before the worker provisions it.
    try:
        for _ in range(2):
            with pytest.raises(OSError, match="missing capture"):
                getattr(module, phase)()
            path.mkdir(exist_ok=True)  # Try a directory on the second call.
    finally:
        module.stop()
    native.assert_not_called()
    sudo.assert_not_called()
    network.assert_not_called()
