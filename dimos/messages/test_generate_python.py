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
from dimos.msgs.raw.sensor_msgs.CameraInfo import CameraInfo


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


def test_generated_messages_have_independent_defaults() -> None:
    first = CameraInfo()
    first.header.frame_id = "left"
    first.K[0] = 480.0
    first.D.append(0.125)

    second = CameraInfo()
    assert (second.header.frame_id, second.K[0], second.D) == ("", 0.0, [])
