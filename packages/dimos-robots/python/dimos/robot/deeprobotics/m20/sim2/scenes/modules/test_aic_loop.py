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

from __future__ import annotations

from pathlib import Path
import sys

import pytest

from dimos.robot.deeprobotics.m20.sim2.scenes.modules import aic_loop

pytest.importorskip("pxr")


def test_the_builder_refuses_a_spawn_path_the_scene_does_not_mount(
    tmp_path: Path, monkeypatch
) -> None:
    locations = tmp_path / "locations.toml"
    locations.write_text(
        '[spawn]\npath = "/elsewhere/spawn"\nposition = [0.0, 0.0, 0.0]\nyaw_deg = 0.0\nlow = [-0.5, -0.5, -0.8]\nhigh = [0.5, 0.5, 1.2]\n\n[locations]\n'
    )
    monkeypatch.setattr(sys, "argv", ["aic_loop", "--locations", str(locations)])
    with pytest.raises(SystemExit):
        aic_loop.main()
