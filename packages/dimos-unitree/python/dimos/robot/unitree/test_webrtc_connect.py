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

from pathlib import Path

import pytest

from dimos.utils.testing.headless_audio import run_headless


@pytest.mark.parametrize(
    "module", ["dimos.robot.unitree.connection", "dimos.robot.unitree.unitree_skill_container"]
)
def test_headless_import_is_quiet(module: str, tmp_path: Path) -> None:
    code = f"import {module}, sounddevice; sounddevice.OutputStream"
    assert run_headless(code, tmp_path) == ""
