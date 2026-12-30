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


"""Author and read USD drives used by the MuJoCo backend; targets use SI units."""

from collections.abc import Callable
import math
from pathlib import Path
from typing import NamedTuple

import mujoco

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


class UsdDrive(NamedTuple):
    """A joint's USD drive in SI units: meters for a slider, radians for a hinge."""

    stiffness: float
    damping: float
    target_position: float
    target_velocity: float


def _drive_kind(pxr: Pxr, joint: Prim) -> str:
    return "linear" if joint.IsA(pxr.UsdPhysics.PrismaticJoint) else "angular"


def _write_mjc_servo(pxr: Pxr, actuator: Prim, kp: float, kd: float) -> None:
    bias = actuator.GetAttribute("mjc:biasType")
    was_a_motor = not (bias and bias.HasAuthoredValue() and str(bias.Get()) != "none")
    doubles = pxr.Sdf.ValueTypeNames.DoubleArray
    # A velocity drive's control is its target velocity (scaled by kd); a position drive's is its target position.
    gain = kp if kp != 0 else kd
    actuator.CreateAttribute("mjc:gainPrm", doubles).Set(
        [float(gain), *[0.0] * (mujoco.mjNGAIN - 1)]
    )
    actuator.CreateAttribute("mjc:biasPrm", doubles).Set(
        [0.0, -float(kp), -float(kd), *[0.0] * (mujoco.mjNBIAS - 3)]
    )
    actuator.CreateAttribute("mjc:biasType", pxr.Sdf.ValueTypeNames.Token).Set("affine")
    limits = actuator.GetAttribute("mjc:ctrlRange:min"), actuator.GetAttribute("mjc:ctrlRange:max")
    if was_a_motor and all(limit and limit.HasAuthoredValue() for limit in limits):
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
) -> dict[str, UsdDrive]:
    """Read SI targets by full USD path, or by local joint name for one mounted robot."""
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(layer_from(pxr, usd, "a robot", root))
    return _stage_drives(pxr, stage, key)


def _stage_drives(pxr: Pxr, stage: Stage, key: Callable[[Prim], str]) -> dict[str, UsdDrive]:
    drives = {}
    for prim in stage.Traverse():
        if not prim.IsA(pxr.UsdPhysics.Joint):
            continue
        kind = _drive_kind(pxr, prim)
        drive = pxr.UsdPhysics.DriveAPI(prim, kind)
        stiffness, damping = drive.GetStiffnessAttr(), drive.GetDampingAttr()
        # Stiffness defaults to zero, so a velocity drive may author only its damping.
        if not any(gain and gain.HasAuthoredValue() for gain in (stiffness, damping)):
            continue
        maximum = drive.GetMaxForceAttr()
        # A drive allowed no force is no drive: it gets no servo and no starting target.
        if maximum and maximum.HasAuthoredValue() and maximum.Get() <= 0:
            continue
        name = key(prim)
        if name in drives:
            raise ValueError(f"ambiguous USD drive: {name}")
        position = float(drive.GetTargetPositionAttr().Get() or 0.0)
        velocity = float(drive.GetTargetVelocityAttr().Get() or 0.0)
        kp, kd = float(stiffness.Get() or 0.0), float(damping.Get() or 0.0)
        if kind == "angular":
            # Targets are in degrees; dimos robot assets author angular gains per radian, as their controllers use them.
            position, velocity = math.radians(position), math.radians(velocity)
        drives[name] = UsdDrive(kp, kd, position, velocity)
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
        maximum = pxr.UsdPhysics.DriveAPI(prim, _drive_kind(pxr, prim)).GetMaxForceAttr()
        limited = bool(maximum and maximum.HasAuthoredValue() and maximum.Get() < float("inf"))
        actuator = actuators.get(str(prim.GetPath()))
        if actuator is None:
            folder = str(stage.GetDefaultPrim().GetPath().AppendChild("dimos_drives"))
            stage.DefinePrim(folder, "Scope")
            taken = {child.GetName() for child in stage.GetPrimAtPath(folder).GetChildren()}
            name = unused_name(frame_name(prim), taken)
            actuator = stage.DefinePrim(f"{folder}/{name}", "MjcActuator")
            actuator.CreateRelationship("mjc:target").SetTargets([prim.GetPath()])
        drive = drives[frame_path(prim)]
        _write_mjc_servo(pxr, actuator, drive.stiffness, drive.damping)
        if limited:
            actuator.CreateAttribute("mjc:forceLimited", pxr.Sdf.ValueTypeNames.Token).Set("true")
            for suffix, sign in (("min", -1), ("max", 1)):
                actuator.CreateAttribute(
                    f"mjc:forceRange:{suffix}", pxr.Sdf.ValueTypeNames.Double
                ).Set(sign * float(maximum.Get()))
        changed = True
    return str(layer.ExportToString()) if changed else usd
