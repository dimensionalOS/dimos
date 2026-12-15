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


"""A pinned survey as ordinary Sim2 hardware. No capture or fitting packages at runtime."""

import hashlib
import json
from pathlib import Path

from dimos.hardware.hardware_module import Mounts
from dimos.sim2.scene import SimScene, SimSceneConfig, scene_usd


class SurveyedRoom(SimScene):
    """Mount hardware at the reviewed start of a phone-derived workspace."""

    config: SimSceneConfig
    mounts = Mounts(main="world/spawn")


def load_room(output: Path, revision: str) -> SimSceneConfig:
    """Check all runtime inputs against the revision selected before a trial."""
    raw = (output / "report.json").read_bytes()
    if hashlib.sha256(raw).hexdigest() != revision:
        raise ValueError("Different room revision")
    report = json.loads(raw)
    for name in ("room.json", "scene.usda", "occupancy.lcm"):
        if hashlib.sha256((output / name).read_bytes()).hexdigest() != report["sha256"][name]:
            raise ValueError(f"Changed {name}. Re-export and validate the reviewed scene")
    return SimSceneConfig(usd=scene_usd(output / "scene.usda"))
