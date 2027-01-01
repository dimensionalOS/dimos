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

"""The USD of a sensor that is one rigid frame."""

from dimos.robot.assets.model import UsdModel
from dimos.utils.usd_utils.pxr import load_pxr


def sensor_model(kind: str, frame: str) -> UsdModel:
    """A single rigid sensor frame under its hardware root, before mounting."""
    pxr = load_pxr()
    stage = pxr.Usd.Stage.CreateInMemory()
    pxr.UsdGeom.SetStageMetersPerUnit(stage, 1)
    pxr.UsdGeom.SetStageUpAxis(stage, pxr.UsdGeom.Tokens.z)
    top = pxr.UsdGeom.Xform.Define(stage, f"/{kind}").GetPrim()
    stage.SetDefaultPrim(top)
    path = top.GetPath().AppendChild(pxr.Tf.MakeValidIdentifier(frame))
    body = pxr.UsdGeom.Xform.Define(stage, path).GetPrim()
    pxr.UsdPhysics.RigidBodyAPI.Apply(body)
    return UsdModel.from_layer(str(stage.GetRootLayer().ExportToString()))
