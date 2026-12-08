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


from pathlib import Path

from dimos.messages.generate_python import generate


def test_regenerating_keeps_unchanged_modules_and_drops_stale_ones(tmp_path: Path) -> None:
    out = tmp_path / "raw"
    generate(out)
    time_module = out / "std_msgs" / "Time.py"
    before = time_module.stat().st_ino
    stale = out / "std_msgs" / "Removed.py"
    stale.write_text("")

    generate(out)

    # Same file, never deleted and rewritten, so a running process importing it during a reinstall finds it.
    assert time_module.stat().st_ino == before
    assert not stale.exists()
