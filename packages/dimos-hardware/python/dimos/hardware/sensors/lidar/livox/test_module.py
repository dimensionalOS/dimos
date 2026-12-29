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

from pydantic import ValidationError
import pytest

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.core.native_module import NativeModuleConfig
from dimos.hardware.sensors.lidar.livox.module import Mid360Config

_RUST_SRC = DIMOS_PROJECT_ROOT / "packages/dimos-hardware/crates/dimos-livox/src"


def _wire_fields() -> set[str]:
    own = set(Mid360Config.model_fields) - set(NativeModuleConfig.model_fields)
    return own | {"frame_id"}


@pytest.mark.parametrize("rate", [0.0, -1.0, float("nan"), float("inf")])
def test_rejects_invalid_replay_rate(rate: float) -> None:
    with pytest.raises(ValidationError, match="replay_rate"):
        Mid360Config(replay_rate=rate)


@pytest.mark.parametrize("rate", [None, 0.5])
def test_config_dict_is_the_wire_config(rate: float | None) -> None:
    config = Mid360Config(host_ip=None, pcap=None, replay_rate=rate, multicast_ip=None)
    wire = config.to_config_dict()
    assert set(wire) == _wire_fields()
    # Nones cross as nulls, never as missing keys.
    assert wire["host_ip"] is None
    assert wire["lidar_ip"] is None
    assert wire["pcap"] is None
    assert wire["replay_rate"] == rate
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
