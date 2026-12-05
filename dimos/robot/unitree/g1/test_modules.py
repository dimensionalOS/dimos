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

"""The python configs and the rust structs agree field for field."""

from pathlib import Path

import pytest

from dimos.core.native_module import NativeModuleConfig
from dimos.robot.unitree.g1.modules import G1HighLevelConfig, G1JointsConfig

_SRC = Path(__file__).parent / "rust" / "src"


def _rust_fields(source: Path) -> set[str]:
    struct = source.read_text().split("pub struct Config {", 1)[1].split("\n}", 1)[0]
    return {
        line.split(":")[0].strip().removeprefix("pub ")
        for line in struct.splitlines()
        if ": " in line and not line.strip().startswith(("//", "#"))
    }


@pytest.mark.parametrize(
    ("config", "source"),
    [(G1HighLevelConfig, "high_level.rs"), (G1JointsConfig, "joints.rs")],
)
def test_the_wire_config_has_every_rust_field(
    config: type[NativeModuleConfig], source: str
) -> None:
    assert set(config().to_config_dict()) == _rust_fields(_SRC / source)


def test_default_gains_cover_the_29_joints() -> None:
    config = G1JointsConfig()
    assert len(config.kp) == len(config.kd) == 29
