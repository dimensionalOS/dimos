# Copyright 2026-2027 Dimensional Inc.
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

from dimos.codebase_checks.sources import dimos_dirs
from dimos.constants import DIMOS_PROJECT_ROOT


def test_the_hardware_golden_test_reads_the_usd_fixtures_of_the_rust_tests() -> None:
    """The golden test names the fixture archive by the first 32 digits of its SHA-256.

    Core's own test compares the Rust test helpers with the same file.
    """
    fixtures = (DIMOS_PROJECT_ROOT / "packages/dimos-core/crates/usd-fixtures.nix").read_text()
    match = re.search(r'sha256 = "([0-9a-f]{64})";', fixtures)
    assert match is not None
    (golden,) = (
        path
        for folder in dimos_dirs()
        if (path := folder / "hardware" / "test_usd_hardware_golden.py").is_file()
    )
    assert f'"{match.group(1)[:32]}/dimos_module_usd_fixtures/' in golden.read_text()
