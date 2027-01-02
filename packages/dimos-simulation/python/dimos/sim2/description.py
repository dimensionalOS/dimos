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

"""Read a robot description's joints from its USD."""

from dimos.robot.assets.model import UsdModel
from dimos.utils.usd_utils.pxr import frame_path, layer_from, load_pxr


def joint_paths(scene: UsdModel) -> dict[str, str]:
    """Map a device's declared joint names to its USD prim paths, before namespace."""
    pxr = load_pxr()
    root = scene.source_path.parent if scene.source_path else None
    stage = pxr.Usd.Stage.Open(layer_from(pxr, scene.usd, "joint names", root))
    return {
        str(prim.GetDisplayName() or prim.GetName()): frame_path(prim)
        for prim in stage.Traverse()
        if prim.IsA(pxr.UsdPhysics.Joint)
    }
