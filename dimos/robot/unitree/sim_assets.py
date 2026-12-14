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

"""Drive units in the original Unitree simulation exports."""

import math
from pathlib import Path

from dimos.robot.assets.model import UsdModel
from dimos.utils.data import get_data
from dimos.utils.usd_utils.pxr import layer_from, load_pxr


def _radian_targets(path: Path) -> UsdModel:
    """These two exports wrote MuJoCo qpos into USD angular drives in radians.

    Normalize these pinned files when loading. Every consumer of the published
    USD then sees standard angular targets in degrees, including external tools.
    """
    model = UsdModel.from_file(path)
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(layer_from(pxr, model.usd, "Unitree body", path.parent))
    for prim in stage.Traverse():
        attr = prim.GetAttribute("drive:angular:physics:targetPosition")
        if attr and attr.HasAuthoredValue():
            attr.Set(math.degrees(float(attr.Get())))
    return UsdModel.from_layer(stage.GetRootLayer().ExportToString(), source_path=path)


def g1_usd() -> UsdModel:
    return _radian_targets(get_data("da44c8972aa41647f8c401e52bbbcbba/g1_sim_usd") / "g1.usda")


def go2_usd() -> UsdModel:
    return _radian_targets(get_data("8f8c37ba2b87348bcedda9a7f85f33e5/go2_sim_usd") / "go2.usda")
