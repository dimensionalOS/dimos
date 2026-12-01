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


import re

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.perception.fiducial.detector import FiducialDetectorConfig

RUST_MODULE = DIMOS_PROJECT_ROOT / "dimos/perception/fiducial/rust/src/module.rs"


def test_every_field_the_rust_config_requires_is_sent() -> None:
    # The Rust config has no defaults and rejects unknown keys, so the two field lists must match exactly.
    rust_config = RUST_MODULE.read_text().split("pub struct Config {")[1].split("\n}")[0]
    rust_fields = set(re.findall(r"^\s+(\w+):", rust_config, re.MULTILINE))
    assert set(FiducialDetectorConfig(tag_size_m=0.16).to_config_dict()) == rust_fields
