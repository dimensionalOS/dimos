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

"""Exercise the installed registry, both guides, measurement and USD authoring."""

import json
from pathlib import Path
import subprocess
import sys

import numpy as np

from dimos.real2sim.scenes import author
from dimos.real2sim.survey.alignment import fit_alignment

if __name__ == "__main__":
    cli = [Path(sys.executable).with_name("dimos"), "real2sim"]
    assert "inventory.json" in subprocess.check_output([*cli, "guide"], text=True)
    assert "reviews/initial" in subprocess.check_output([*cli, "guide", "--reviewer"], text=True)
    tools = json.loads(subprocess.check_output([*cli, "tools"]))
    assert {"fit_alignment", "support"} <= {tool["name"] for tool in tools}

    corners = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0]])
    pose = fit_alignment(corners, corners * 2 + [1, 2, 0.8])
    center = pose.apply(corners.mean(axis=0))
    np.testing.assert_allclose(center, [2, 3, 0.8])
    stage = author.new_stage()
    author.support(stage, "/world/table", tuple(center), (2, 2), 0.04, (0.5, 0.5, 0.5))
    assert stage.GetPrimAtPath("/world/table/top_contact").IsValid()
