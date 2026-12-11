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

"""Explicit G1 motor variants, independent of the selected control policy."""

import json
from pathlib import Path
from typing import Any

import numpy as np

from dimos.robot.assets.model import UsdModel
from dimos.utils.usd_utils.pxr import layer_from, load_pxr


def model15_parameters() -> dict[str, Any]:
    """Pinned manufacturer motor parameters used by Holosoma's Model 15 plant."""
    parameters: dict[str, Any] = json.loads(
        Path(__file__).with_name("assets").joinpath("model15.json").read_text()
    )
    return parameters


def model15_usd(model: UsdModel) -> UsdModel:
    """Overlay motor dynamics without changing links, contacts, tools or gains.

    Newton's USD compiler consumes newton:armature/friction; author the equivalent
    MuJoCo attributes too so the asset describes the same joint to either reader.
    This does not add upstream's ankle linkage tendons or claim full plant parity.
    """
    pxr = load_pxr()
    layer = layer_from(pxr, model.usd, "G1 Model 15", model.asset_root)
    stage = pxr.Usd.Stage.Open(layer)
    parameters = model15_parameters()
    joints = {joint["name"]: joint for joint in parameters["joints"]}
    found = set()
    for prim in stage.Traverse():
        if not prim.IsA(pxr.UsdPhysics.RevoluteJoint) or prim.GetName() not in joints:
            continue
        name = prim.GetName()
        joint = joints[name]
        found.add(name)
        revolute = pxr.UsdPhysics.RevoluteJoint(prim)
        revolute.GetLowerLimitAttr().Set(float(np.rad2deg(joint["range"][0])))
        revolute.GetUpperLimitAttr().Set(float(np.rad2deg(joint["range"][1])))
        for attr, value in {
            "newton:armature": joint["armature"],
            "mjc:armature": joint["armature"],
            "newton:friction": parameters["joint_friction"],
            "mjc:frictionloss": parameters["joint_friction"],
            "mjc:actuatorfrcrange:min": -joint["effort_limit"],
            "mjc:actuatorfrcrange:max": joint["effort_limit"],
        }.items():
            prim.CreateAttribute(attr, pxr.Sdf.ValueTypeNames.Float).Set(float(value))
    if found != joints.keys():
        raise ValueError(f"G1 Model 15 asset is missing joints: {sorted(joints.keys() - found)}")
    return UsdModel.from_layer(layer.ExportToString(), source_path=model.source_path)
