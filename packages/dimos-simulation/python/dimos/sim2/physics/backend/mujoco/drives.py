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


"""Author and read USD drives used by the MuJoCo backend; targets use SI units."""

from collections.abc import Callable, Mapping
from functools import partial
from pathlib import Path

import numpy as np

from dimos.utils.usd_utils.pxr import (
    Prim,
    Pxr,
    Stage,
    frame_name,
    frame_path,
    layer_from,
    load_pxr,
    unused_name,
)


def usd_with_drives(
    usd: str, drives: Mapping[str, tuple[float, float, float]], root: Path | str | None = None
) -> str:
    if not drives:
        return usd
    pxr = load_pxr()
    layer = layer_from(pxr, usd, "a robot", root)
    stage = pxr.Usd.Stage.Open(layer)
    joints = {frame_path(prim): prim for prim in stage.Traverse() if _is_joint(pxr, prim)}
    actuators = {
        str(targets[0]): prim
        for prim in stage.Traverse()
        if prim.GetTypeName() == "MjcActuator"
        and (targets := prim.GetRelationship("mjc:target").GetTargets())
    }
    missing = sorted(set(drives) - set(joints))
    if missing:
        raise ValueError(f"no joint for {missing} in this layer; it has {sorted(joints)}")
    for name, (kp, kd, target) in drives.items():
        joint = joints[name]
        drive = pxr.UsdPhysics.DriveAPI.Apply(joint, _drive_kind(pxr, joint))
        drive.CreateStiffnessAttr(float(kp))
        drive.CreateDampingAttr(float(kd))
        drive.CreateTargetPositionAttr(
            float(target if _drive_kind(pxr, joint) == "linear" else np.degrees(target))
        )
        actuator = actuators.get(str(joint.GetPath()))
        if actuator is None:
            continue
        _write_mjc_servo(pxr, actuator, kp, kd)
    return str(layer.ExportToString())


def _drive_kind(pxr: Pxr, joint: Prim) -> str:
    return "linear" if joint.IsA(pxr.UsdPhysics.PrismaticJoint) else "angular"


def _is_joint(pxr: Pxr, prim: Prim) -> bool:
    return bool(prim.IsA(pxr.UsdPhysics.Joint))


def _write_mjc_servo(pxr: Pxr, actuator: Prim, kp: float, kd: float) -> None:
    bias = actuator.GetAttribute("mjc:biasType")
    was_a_motor = not (bias and bias.HasAuthoredValue() and str(bias.Get()) != "none")
    doubles = pxr.Sdf.ValueTypeNames.DoubleArray
    # A pure velocity drive scales its control by kd. A position drive
    # takes a position control and applies kd only to measured velocity.
    gain = kp if kp != 0 else kd
    actuator.CreateAttribute("mjc:gainPrm", doubles).Set([float(gain), *[0.0] * 9])
    actuator.CreateAttribute("mjc:biasPrm", doubles).Set([0.0, -float(kp), -float(kd), *[0.0] * 7])
    actuator.CreateAttribute("mjc:biasType", pxr.Sdf.ValueTypeNames.Token).Set("affine")
    if not was_a_motor:
        return
    # Only an effort motor's control range becomes a force limit on conversion.
    limits = actuator.GetAttribute("mjc:ctrlRange:min"), actuator.GetAttribute("mjc:ctrlRange:max")
    if all(limit and limit.HasAuthoredValue() for limit in limits):
        low, high = (float(limit.Get()) for limit in limits)
        if low < high:
            token = pxr.Sdf.ValueTypeNames.Token
            double = pxr.Sdf.ValueTypeNames.Double
            actuator.CreateAttribute("mjc:forceLimited", token).Set("true")
            actuator.CreateAttribute("mjc:forceRange:min", double).Set(low)
            actuator.CreateAttribute("mjc:forceRange:max", double).Set(high)
    actuator.CreateAttribute("mjc:ctrlLimited", pxr.Sdf.ValueTypeNames.Token).Set("false")


def usd_drives(
    usd: str,
    root: Path | str | None = None,
    *,
    key: Callable[[Prim], str] = frame_path,
) -> dict[str, tuple[float, float, float]]:
    """Read SI targets by full USD path, or by local joint name for one mounted robot."""
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(layer_from(pxr, usd, "a robot", root))
    return _stage_drives(pxr, stage, key)


def _stage_drives(
    pxr: Pxr, stage: Stage, key: Callable[[Prim], str]
) -> dict[str, tuple[float, float, float]]:
    drives = {}
    for prim in stage.Traverse():
        if not _is_joint(pxr, prim):
            continue
        kind = _drive_kind(pxr, prim)
        drive = pxr.UsdPhysics.DriveAPI(prim, kind)
        stiffness = drive.GetStiffnessAttr()
        if not stiffness or not stiffness.HasAuthoredValue():
            continue
        name = key(prim)
        if name in drives:
            raise ValueError(f"ambiguous USD drive: {name}")
        target = float(drive.GetTargetPositionAttr().Get() or 0.0)
        drives[name] = (
            float(stiffness.Get()),
            float(drive.GetDampingAttr().Get() or 0.0),
            target if kind == "linear" else float(np.deg2rad(target)),
        )
    return drives


def usd_with_mjc_servos(usd: str, root: Path | str | None = None) -> str:
    """Spell every UsdPhysics drive as the ``mjc:`` attributes MuJoCo's USD reader reads, which ignores DriveAPI, so the asset stays standard USD."""
    pxr = load_pxr()
    layer = layer_from(pxr, usd, "a robot", root)
    # One stage for reading the drives and writing the servos: opening a room's takes most of a second.
    stage = pxr.Usd.Stage.Open(layer)
    drives = _stage_drives(pxr, stage, frame_path)
    if not drives:
        return usd
    actuators = {
        str(targets[0]): prim
        for prim in stage.Traverse()
        if prim.GetTypeName() == "MjcActuator"
        and (targets := prim.GetRelationship("mjc:target").GetTargets())
    }
    changed = False
    for prim in list(stage.Traverse()):
        if not prim.IsA(pxr.UsdPhysics.Joint) or frame_path(prim) not in drives:
            continue
        actuator = actuators.get(str(prim.GetPath()))
        if actuator is None:
            folder = stage.GetDefaultPrim().GetPath().AppendChild("dimos_drives")
            stage.DefinePrim(folder, "Scope")
            name = unused_name(
                frame_name(prim),
                partial(_child_exists, stage, str(folder)),
            )
            actuator = stage.DefinePrim(folder.AppendChild(name), "MjcActuator")
            actuator.CreateRelationship("mjc:target").SetTargets([prim.GetPath()])
        kp, kd, _target = drives[frame_path(prim)]
        _write_mjc_servo(pxr, actuator, kp, kd)
        drive = pxr.UsdPhysics.DriveAPI(
            prim, "linear" if prim.IsA(pxr.UsdPhysics.PrismaticJoint) else "angular"
        )
        maximum = drive.GetMaxForceAttr()
        if maximum and maximum.HasAuthoredValue() and 0 < maximum.Get() < float("inf"):
            actuator.CreateAttribute("mjc:forceLimited", pxr.Sdf.ValueTypeNames.Token).Set("true")
            for suffix, sign in (("min", -1), ("max", 1)):
                actuator.CreateAttribute(
                    f"mjc:forceRange:{suffix}", pxr.Sdf.ValueTypeNames.Double
                ).Set(sign * float(maximum.Get()))
        changed = True
    return str(layer.ExportToString()) if changed else usd


def _child_exists(stage: Stage, folder: str, name: str) -> bool:
    return bool(stage.GetPrimAtPath(f"{folder}/{name}"))
