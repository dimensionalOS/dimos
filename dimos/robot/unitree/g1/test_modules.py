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

"""The Rust tests parse these dumps of the Python configs (rust/tests/fixtures); regenerate them when a default changes."""

import json
from pathlib import Path

import pytest

from dimos.core.native_module import NativeModuleConfig
from dimos.robot.unitree.g1.modules import G1HighLevelConfig, G1JointsConfig

_FIXTURES = Path(__file__).parent / "rust" / "tests" / "fixtures"


@pytest.mark.parametrize(
    ("config", "fixture"),
    [(G1HighLevelConfig, "high_level_config.json"), (G1JointsConfig, "joints_config.json")],
)
def test_rust_fixture_is_the_default_config(config: type[NativeModuleConfig], fixture: str) -> None:
    dump = json.loads(json.dumps(config().to_config_dict()))
    assert json.loads((_FIXTURES / fixture).read_text()) == dump
