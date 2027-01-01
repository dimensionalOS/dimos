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

"""Puts the configuration of the M20 controller into the wheel and the sdist.

The file belongs to the crate dimos-m20-controller, which builds it into the controller.
The reference simulation of that controller, dimos/simulation/m20_policy_sim, reads the same
file, and an installed dimos-robots has no crate. An editable install gets no copy:
config.py finds the crate of the checkout.
"""

from pathlib import Path
from typing import Any

from hatchling.builders.hooks.plugin.interface import BuildHookInterface

CRATE_FILE = "crates/dimos-m20-controller/m20_controller.toml"
PACKAGED = "dimos/simulation/m20_policy_sim/m20_controller.toml"


class ControllerConfig(BuildHookInterface):
    def initialize(self, version: str, build_data: dict[str, Any]) -> None:
        root = Path(self.root)
        # An sdist holds the copy already, and the wheel takes it from there by its path.
        if version == "editable" or (root / PACKAGED).is_file():
            return
        build_data["force_include"][str(root.parent / CRATE_FILE)] = PACKAGED
