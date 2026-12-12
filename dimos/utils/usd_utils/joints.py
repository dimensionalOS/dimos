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

"""A USD's kinematics read straight off its UsdPhysics joints: each joint, and the fixed joints its nested bodies imply; and ``weld``, which writes one."""

from __future__ import annotations

from pathlib import Path
from typing import TYPE_CHECKING, Any
import warnings

import numpy as np
from scipy.spatial.transform import Rotation

from dimos.robot.assets.model import JointDescription
from dimos.utils.logging_config import setup_logger
from dimos.utils.usd_utils.pxr import (
    Prim,
    Pxr,
    Stage,
    frame_name,
    frame_path,
    load_pxr,
    open_stage,
    unused_name,
)

if TYPE_CHECKING:
    from numpy.typing import NDArray

logger = setup_logger()

_JOINT_TYPES = {
    "PhysicsRevoluteJoint": "revolute",
    "PhysicsPrismaticJoint": "prismatic",
    "PhysicsFixedJoint": "fixed",
    "PhysicsJoint": "floating",
}

# A floating joint with these axes locked is planar.
_OUT_OF_PLANE = ("transZ", "rotX", "rotY")

_AXIS_TOKENS = {"X": (1.0, 0.0, 0.0), "Y": (0.0, 1.0, 0.0), "Z": (0.0, 0.0, 1.0)}


def usd_joints(usd: str, root: Path | str | None = None) -> tuple[JointDescription, ...]:
    """Every joint of the layer, then a fixed joint for each nested body no joint holds."""
    pxr = load_pxr()
    stage = open_stage(usd, root=root)
    links = _links_of(pxr, stage)
    default_prim = stage.GetDefaultPrim()
    world = frame_path(default_prim) if default_prim else None
    joint_prims = _joint_prims(pxr, stage)
    # Every name the layer already uses: a frame or joint this reader adds must not take one.
    taken = set(links) | {frame_name(prim) for prim in joint_prims}
    joints = [joint for prim in joint_prims for joint in _joints_of(pxr, prim, taken, world)]
    # Only independent joints have positions in joint_state. A follower cannot lead.
    leaders = {
        joint.name
        for joint in joints
        if joint.type in ("revolute", "continuous", "prismatic") and joint.mimic is None
    }
    for joint in joints:
        if joint.mimic and joint.mimic[0] not in leaders:
            raise ValueError(
                f"{joint.name} cannot mimic {joint.mimic[0]}: expected an independent moving joint"
            )
    return (*joints, *_nested_fixed_joints(pxr, links, joints, taken))


def rigid_body_root(usd: str, root: Path | str | None = None) -> str:
    """The robot's base body (e.g. Go2 base_link, G1 pelvis): the rigid body that no joint or enclosing body holds."""
    # With none, the one body every joint hangs off.
    pxr = load_pxr()
    stage = open_stage(usd, root=root)
    links = _links_of(pxr, stage)
    joints = _joint_prims(pxr, stage)
    held = {joint_body_frame(prim, "physics:body1") for prim in joints}
    held |= {name for name, prim in links.items() if _link_ancestor(pxr, prim) is not None}
    roots = [name for name in links if name not in held]
    if not roots:
        parents = {name for prim in joints if (name := joint_body_frame(prim, "physics:body0"))}
        return next(iter(parents)) if len(parents) == 1 else next(iter(links), "")
    if len(roots) > 1:
        logger.warning(f"this layer has more than one root link ({roots}); taking the first")
    return roots[0]


def weld(stage: Stage, parent: str, child: str) -> Prim:
    """For simulations to connect mounted/attached things to their mount-point."""
    # A PhysicsFixedJoint in ``child`` holding it where it stands, from the nearest rigid body at or above ``parent`` (else the world).
    pxr = load_pxr()
    held = stage.GetPrimAtPath(f"/{child}")
    body = stage.GetPrimAtPath(f"/{parent}")
    while body and not body.IsPseudoRoot() and not body.HasAPI(pxr.UsdPhysics.RigidBodyAPI):
        body = body.GetParent()
    joint = pxr.UsdPhysics.FixedJoint.Define(stage, held.GetPath().AppendChild("weld"))
    cache = pxr.UsdGeom.XformCache()
    if body and not body.IsPseudoRoot():
        joint.CreateBody0Rel().SetTargets([body.GetPath()])
        offset, _ = cache.ComputeRelativeTransform(held, body)
    else:
        offset = cache.GetLocalToWorldTransform(held)
    joint.CreateBody1Rel().SetTargets([held.GetPath()])
    placed = pxr.Gf.Transform(offset)
    joint.CreateLocalPos0Attr(pxr.Gf.Vec3f(placed.GetTranslation()))
    joint.CreateLocalRot0Attr(pxr.Gf.Quatf(placed.GetRotation().GetQuat()))
    joint.CreateLocalPos1Attr(pxr.Gf.Vec3f(0.0, 0.0, 0.0))
    joint.CreateLocalRot1Attr(pxr.Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    return joint.GetPrim()


def _links_of(pxr: Pxr, stage: Stage) -> dict[str, Prim]:
    return {
        frame_path(prim): prim
        for prim in stage.Traverse()
        if prim.HasAPI(pxr.UsdPhysics.RigidBodyAPI)
    }


def _joint_prims(pxr: Pxr, stage: Stage) -> list[Prim]:
    # A joint excluded from articulation closes a loop (UsdPhysics), so it is no tf edge.
    return [
        prim
        for prim in stage.Traverse()
        if prim.IsA(pxr.UsdPhysics.Joint)
        and not pxr.UsdPhysics.Joint(prim).GetExcludeFromArticulationAttr().Get()
    ]


def _link_ancestor(pxr: Pxr, prim: Prim) -> Prim | None:
    parent = prim.GetParent()
    while parent and parent.GetPath() != pxr.Sdf.Path.absoluteRootPath:
        if parent.HasAPI(pxr.UsdPhysics.RigidBodyAPI):
            return parent
        parent = parent.GetParent()
    return None


def _joints_of(pxr: Pxr, prim: Prim, taken: set[str], world: str | None) -> list[JointDescription]:
    """One USD joint as joints whose frame is the child's: itself, plus a fixed joint off its anchor when a moving joint sits off the child's origin."""
    # UsdPhysics puts the joint at localPose0 in body0 and localPose1 in body1, so at rest child = parent_from_joint * inv(child_from_joint).
    joint = pxr.UsdPhysics.Joint(prim)
    named = joint_body_frame(prim, "physics:body0")
    parent = named or world
    child = joint_body_frame(prim, "physics:body1")
    if parent is None or child is None:
        logger.warning(f"skipping joint {prim.GetPath()}: it does not name both bodies")
        return []

    kind = _JOINT_TYPES.get(str(prim.GetTypeName()), "fixed")
    if kind == "floating" and all(
        f"PhysicsLimitAPI:{axis}" in {str(name) for name in prim.GetAppliedSchemas()}
        for axis in _OUT_OF_PLANE
    ):
        kind = "planar"
    lower, upper = _limits_of(prim, kind)
    if kind == "revolute" and lower is None:
        kind = "continuous"

    rot0 = _rotation_of(joint.GetLocalRot0Attr().Get())
    rot1 = _rotation_of(joint.GetLocalRot1Attr().Get())
    pos0 = _vector_of(joint.GetLocalPos0Attr().Get())
    pos1 = _vector_of(joint.GetLocalPos1Attr().Get())
    child_rotation = rot0 * rot1.inv()
    child_xyz = pos0 - child_rotation.apply(pos1)
    if named is None:
        # Fixed to the world: the child's own transform is where it sits.
        child_xyz, child_rotation = _decompose(
            pxr,
            _pose_in(
                pxr,
                prim.GetStage().GetPrimAtPath(
                    prim.GetRelationship("physics:body1").GetTargets()[0]
                ),
                prim.GetStage().GetDefaultPrim(),
            ),
        )

    name = frame_name(prim)
    anchored = kind != "fixed" and bool(np.any(pos1))
    moving = JointDescription(
        name=name,
        type=kind,
        parent_link=parent,
        child_link=unused_name(f"{name}_anchor", taken) if anchored else child,
        origin_xyz=_float_triple(child_xyz + child_rotation.apply(pos1) if anchored else child_xyz),
        origin_rpy=_rpy_of(child_rotation),
        lower=lower,
        upper=upper,
        axis=_float_triple(rot1.apply(_axis_of(prim))),
        mimic=_mimic_of(prim),
    )
    if not anchored:
        return [moving]
    anchor = JointDescription(
        name=unused_name(f"{name}_anchor_fixed", taken),
        type="fixed",
        parent_link=moving.child_link,
        child_link=child,
        origin_xyz=_float_triple(-pos1),
    )
    return [moving, anchor]


def _nested_fixed_joints(
    pxr: Pxr, links: dict[str, Prim], joints: list[JointDescription], taken: set[str]
) -> list[JointDescription]:
    """A fixed joint for each body nested in another that no joint holds, where its prim puts it."""
    held = {joint.child_link for joint in joints}
    fixed = []
    for name, prim in links.items():
        ancestor = _link_ancestor(pxr, prim)
        if name in held or ancestor is None:
            continue
        xyz, rotation = _decompose(pxr, _pose_in(pxr, prim, ancestor))
        fixed.append(
            JointDescription(
                name=unused_name(f"{prim.GetName()}_fixed", taken),
                type="fixed",
                parent_link=frame_path(ancestor),
                child_link=name,
                origin_xyz=_float_triple(xyz),
                origin_rpy=_rpy_of(rotation),
            )
        )
    return fixed


def joint_body_frame(prim: Prim, relationship: str) -> str | None:
    targets = prim.GetRelationship(relationship).GetTargets()
    if not targets:
        return None
    body = prim.GetStage().GetPrimAtPath(targets[0])
    if not body:
        logger.warning(f"{prim.GetPath()} {relationship} points at {targets[0]}, which is absent")
        return None
    return frame_path(body)


def _limits_of(prim: Prim, kind: str) -> tuple[float | None, float | None]:
    lower = prim.GetAttribute("physics:lowerLimit")
    upper = prim.GetAttribute("physics:upperLimit")
    if not (lower and upper and lower.HasAuthoredValue() and upper.HasAuthoredValue()):
        return None, None
    if lower.Get() is None or upper.Get() is None:
        return None, None
    # UsdPhysics states a revolute joint's limits in degrees.
    scale = np.pi / 180.0 if kind == "revolute" else 1.0
    return float(lower.Get()) * scale, float(upper.Get()) * scale


def _mimic_of(prim: Prim) -> tuple[str, float, float] | None:
    """The joint it follows, as (leader, multiplier, offset), from PhysxMimicJointAPI on its own axis: PhysX's position + gearing * leader + offset = 0."""
    attribute = prim.GetAttribute("physics:axis")
    token = str(attribute.Get()) if attribute and attribute.IsDefined() else "X"
    instance = f"physxMimicJoint:rot{token}"
    leaders = prim.GetRelationship(f"{instance}:referenceJoint").GetTargets()
    if not leaders:
        return None
    gearing = prim.GetAttribute(f"{instance}:gearing").Get() or 0.0
    offset = prim.GetAttribute(f"{instance}:offset").Get() or 0.0
    # Named as joint_state names it, like the follower: its displayName, else its prim name.
    leader = prim.GetStage().GetPrimAtPath(leaders[0])
    if not leader:
        raise ValueError(f"{prim.GetPath()} cannot mimic missing joint {leaders[0]}")
    return frame_name(leader), -float(gearing), -float(offset)


def _axis_of(prim: Prim) -> NDArray[np.float64]:
    """The axis a joint turns about in its own frame: its axis token, or z for a multi-DOF joint (whose normal localRot1 turns)."""
    attribute = prim.GetAttribute("physics:axis")
    if not attribute or not attribute.IsDefined():
        return np.asarray(_AXIS_TOKENS["Z"])
    token = str(attribute.Get())
    if token not in _AXIS_TOKENS:
        logger.warning(f"{prim.GetPath()} turns about {token!r}, which is no axis; taking X")
    return np.asarray(_AXIS_TOKENS.get(token, _AXIS_TOKENS["X"]))


def _pose_in(pxr: Pxr, prim: Prim, owner: Prim | None) -> Any:
    """Where a prim sits in ``owner`` (an ancestor), through every grouping prim between them; its own scale left out."""
    pose = pxr.Gf.Matrix4d(1.0)
    xformable = pxr.UsdGeom.Xformable(prim)
    if xformable:
        for op in xformable.GetOrderedXformOps():
            if op.GetOpType() != pxr.UsdGeom.XformOp.TypeScale:
                pose = op.GetOpTransform(pxr.Usd.TimeCode.Default()) * pose
    parent = prim.GetParent()
    while parent and parent != owner and parent.GetPath() != pxr.Sdf.Path.absoluteRootPath:
        group = pxr.UsdGeom.Xformable(parent)
        if group:
            pose = pose * group.GetLocalTransformation(pxr.Usd.TimeCode.Default())
        parent = parent.GetParent()
    return pose


def _decompose(pxr: Pxr, matrix: Any) -> tuple[NDArray[np.float64], Rotation]:
    placement = pxr.Gf.Transform(matrix)
    return _vector_of(placement.GetTranslation()), _rotation_of(placement.GetRotation().GetQuat())


def _rotation_of(quat: Any) -> Rotation:
    if quat is None:
        return Rotation.identity()
    imaginary = quat.GetImaginary()
    return Rotation.from_quat([imaginary[0], imaginary[1], imaginary[2], quat.GetReal()])


def _vector_of(value: Any) -> NDArray[np.float64]:
    if value is None:
        return np.zeros(3)
    return np.asarray([value[0], value[1], value[2]], dtype=np.float64)


def _rpy_of(rotation: Rotation) -> tuple[float, float, float]:
    with warnings.catch_warnings():
        warnings.filterwarnings("ignore", message="Gimbal lock detected")
        return _float_triple(rotation.as_euler("xyz"))


def _float_triple(values: Any) -> tuple[float, float, float]:
    return float(values[0]), float(values[1]), float(values[2])
