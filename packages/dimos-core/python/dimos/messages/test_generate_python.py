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

from dimos.constants import DIMOS_PROJECT_ROOT
from dimos.messages.generate_python import generate

MESSAGES = DIMOS_PROJECT_ROOT / "packages" / "dimos-core" / "msgs"


def test_regenerating_keeps_unchanged_modules_and_drops_stale_ones(tmp_path: Path) -> None:
    out = tmp_path / "raw"
    generate(out, MESSAGES)
    time_module = out / "std_msgs" / "Time.py"
    before = time_module.stat().st_ino
    stale = out / "std_msgs" / "Removed.py"
    stale.write_text("")

    generate(out, MESSAGES)

    # Same file, never deleted and rewritten, so a running process importing it during a reinstall finds it.
    assert time_module.stat().st_ino == before
    assert not stale.exists()


def test_a_changed_message_is_swapped_in_whole(tmp_path: Path) -> None:
    lcm = tmp_path / "messages" / "demo_msgs" / "Tick.lcm"
    lcm.parent.mkdir(parents=True)
    lcm.write_text("package demo_msgs;\nstruct Tick {\n    int32_t value;\n}\n")
    out = tmp_path / "raw"
    generate(out, lcm.parent.parent)
    module = out / "demo_msgs" / "Tick.py"
    before = module.stat().st_ino

    lcm.write_text("package demo_msgs;\nstruct Tick {\n    int64_t value;\n}\n")
    generate(out, lcm.parent.parent)

    # A new file renamed over the old one, never the old one rewritten in place, so no reader sees half of it.
    assert module.stat().st_ino != before
    assert ">q" in module.read_text()
    assert list(out.rglob("*.tmp")) == []
