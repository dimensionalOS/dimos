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

import json
import re

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.robot.unitree.go2.dds.module import GO2DDSConfig

CRATE = DIMOS_PROJECT_ROOT / "packages/dimos-unitree/crates/dimos-go2-dds"
RUST_MODULE = CRATE / "src" / "module.rs"
RUST_FIXTURE = CRATE / "tests" / "config.json"


def test_config_fields_match_the_rust_struct():
    """What python sends over stdin is exactly what the rust `Config` declares."""
    body = re.search(r"pub struct Config \{(.*?)\n\}", RUST_MODULE.read_text(), re.DOTALL).group(1)
    rust = set(re.findall(r"^\s*pub (\w+):", body, re.MULTILINE))
    assert set(GO2DDSConfig(executable="x").to_config_dict()) == rust


def test_rust_fixture_is_the_default_config():
    """The rust tests parse this dump; regenerate it when a default changes."""
    dump = json.loads(json.dumps(GO2DDSConfig(executable="x").to_config_dict()))
    assert json.loads(RUST_FIXTURE.read_text()) == dump
