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

"""Writes tests/mid360.rs's fixture: the G1's Mid-360 pattern as Sim2LidarNativeConfig sends it, and Mid360Pattern's own directions for a few firings (run with the repo venv: python tests/fixtures/make_mid360.py)."""

import json
from pathlib import Path

from dimos.sim2.sensors.lidar.modules.native import mid360_pattern_fields
from dimos.simulation.sensors.mid360.pattern import Mid360Pattern
from dimos.utils.data import LfsPath

FIRINGS = (0, 1, 2, 3, 4, 7, 123_457, 123_458, 9_999_999)


def main() -> None:
    pattern = Mid360Pattern.load(
        LfsPath("ffcf65673d32a4bdaa42db93e4de67bf/mid360_pattern/fourier.npz")
    )
    case = {
        **mid360_pattern_fields(pattern),
        "firings": FIRINGS,
        "directions": [pattern.directions(firing, 1)[0].tolist() for firing in FIRINGS],
    }
    Path(__file__).with_name("mid360_pattern.json").write_text(json.dumps(case, indent=2) + "\n")


if __name__ == "__main__":
    main()
