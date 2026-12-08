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

"""Write an xArm's skeleton USD (links, UsdPhysics joints) and one mesh layer per link from UFACTORY's URDF: `python -m dimos.robot.xarm.make_usd <out_dir> xarm6 xarm7`."""

from __future__ import annotations

from pathlib import Path
import sys
from typing import cast
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
import trimesh

from dimos.robot.assets.model import JointDescription, UsdModel
from dimos.robot.manipulators.xarm.config import XARM_ARMS, XArmType, xarm_model
from dimos.utils.logging_config import setup_logger
from dimos.utils.usd_utils.pxr import load_pxr
from dimos.utils.usd_utils.skeleton import usd_with_hashes

logger = setup_logger()

# The prim every frame sits under; the blueprint's namespace goes in front of it.
ROOT = "xarm"

_AXES = {(1, 0, 0): "X", (0, 1, 0): "Y", (0, 0, 1): "Z"}


def _quat(rotation: Rotation) -> str:
    x, y, z, w = rotation.as_quat()
    return f"({w:.9g}, {x:.9g}, {y:.9g}, {z:.9g})"


def _vec(xyz: np.ndarray) -> str:
    return "(" + ", ".join(f"{v:.9g}" for v in xyz) + ")"


def _axis(joint: JointDescription) -> tuple[str, Rotation]:
    """The joint's UsdPhysics axis token, and the turn its frame needs so that axis points the URDF's way (a -X axis is X in a frame turned half about Z)."""
    axis = np.asarray(joint.axis, dtype=float)
    axis /= np.linalg.norm(axis)
    for direction, token in _AXES.items():
        if np.allclose(axis, direction):
            return token, Rotation.identity()
        if np.allclose(axis, -np.asarray(direction)):
            flip = "Z" if token != "Z" else "X"
            return token, Rotation.from_euler(flip.lower(), np.pi)
    raise ValueError(f"{joint.name} turns about {joint.axis}, which is not along X, Y or Z")


def _visuals(xml: str) -> dict[str, list[tuple[Path, np.ndarray, np.ndarray]]]:
    """Each link's visual meshes: (file, xyz, rpy)."""
    visuals: dict[str, list[tuple[Path, np.ndarray, np.ndarray]]] = {}
    for link in ET.fromstring(xml).iter("link"):
        for visual in link.iter("visual"):
            mesh = visual.find("geometry/mesh")
            if mesh is None:
                continue
            origin = visual.find("origin")
            xyz = np.array(
                (origin.get("xyz", "0 0 0") if origin is not None else "0 0 0").split(), float
            )
            rpy = np.array(
                (origin.get("rpy", "0 0 0") if origin is not None else "0 0 0").split(), float
            )
            visuals.setdefault(link.get("name", ""), []).append(
                (Path(mesh.get("filename", "")), xyz, rpy)
            )
    return visuals


def _write_mesh(stl: Path, out: Path) -> None:
    pxr = load_pxr()
    mesh = trimesh.load(stl, force="mesh")
    if not isinstance(mesh, trimesh.Trimesh):
        raise ValueError(f"{stl} is not a single triangle mesh")
    stage = pxr.Usd.Stage.CreateNew(str(out))
    prim = pxr.UsdGeom.Mesh.Define(stage, "/mesh")
    stage.SetDefaultPrim(prim.GetPrim())
    pxr.UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    prim.CreatePointsAttr([pxr.Gf.Vec3f(*map(float, p)) for p in mesh.vertices])
    prim.CreateFaceVertexCountsAttr([3] * len(mesh.faces))
    prim.CreateFaceVertexIndicesAttr([int(i) for i in mesh.faces.reshape(-1)])
    prim.CreateSubdivisionSchemeAttr("none")
    stage.GetRootLayer().Save()


def make_usd(arm: XArmType, out_dir: Path) -> Path:
    """Write <out_dir>/<arm>.usda (with the xArm Gripper) and its meshes under <out_dir>/meshes/<arm>/; returns the .usda."""
    loaded = xarm_model(arm, "xarm").load()
    joints = [j for j in loaded.joints if j.parent_link != loaded.root_link]
    world = loaded.get_joint("world_joint")
    if world is None:
        raise ValueError(f"the {arm} URDF has no world_joint to hang the arm from")
    links = [world.child_link] + [j.child_link for j in joints]

    # Each link's pose at every joint's zero, as the flat prims need it.
    pose = {links[0]: np.eye(4)}
    for joint in joints:
        pose[joint.child_link] = pose[joint.parent_link] @ joint.origin()

    mesh_dir = out_dir / "meshes" / arm
    mesh_dir.mkdir(parents=True, exist_ok=True)
    visuals = _visuals(loaded.xml)
    lines = [
        "#usda 1.0",
        f'(\n    defaultPrim = "{ROOT}"\n    metersPerUnit = 1\n    upAxis = "Z"\n)',
        f'def Xform "{ROOT}"',
        "{",
    ]
    for link in links:
        rotation = Rotation.from_matrix(pose[link][:3, :3])
        lines += [
            f'    def Xform "{link}" (prepend apiSchemas = ["PhysicsRigidBodyAPI"])',
            "    {",
            f"        double3 xformOp:translate = {_vec(pose[link][:3, 3])}",
            f"        quatd xformOp:orient = {_quat(rotation)}",
            '        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]',
        ]
        for index, (stl, xyz, rpy) in enumerate(visuals.get(link, [])):
            name = f"{link}.usdc" if index == 0 else f"{link}_{index}.usdc"
            _write_mesh(stl, mesh_dir / name)
            lines += [
                f'        def Xform "visual{index or ""}" (prepend references = @./meshes/{arm}/{name}@)',
                "        {",
                f"            double3 xformOp:translate = {_vec(xyz)}",
                f"            quatd xformOp:orient = {_quat(Rotation.from_euler('xyz', rpy))}",
                '            uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]',
                "        }",
            ]
        lines.append("    }")
    lines += [
        f'    def PhysicsFixedJoint "{world.name}"',
        "    {",
        f"        rel physics:body1 = </{ROOT}/{links[0]}>",
        "    }",
    ]
    for joint in joints:
        origin = Rotation.from_euler("xyz", joint.origin_rpy)
        body = f"""        rel physics:body0 = </{ROOT}/{joint.parent_link}>
        rel physics:body1 = </{ROOT}/{joint.child_link}>
        point3f physics:localPos0 = {_vec(np.asarray(joint.origin_xyz))}"""
        if joint.type == "fixed":
            lines += [
                f'    def PhysicsFixedJoint "{joint.name}"',
                "    {",
                body,
                f"        quatf physics:localRot0 = {_quat(origin)}",
                "    }",
            ]
            continue
        token, turn = _axis(joint)
        if joint.lower is None or joint.upper is None:
            raise ValueError(
                f"{joint.name} has no limits; make_usd reads the URDF with limited:=true"
            )
        # A joint that follows another (a gripper's fingers) as PhysX's mimic joint: it sits where position + gearing * leader + offset = 0.
        mimic = (
            [
                f"        rel physxMimicJoint:rot{token}:referenceJoint = </{ROOT}/{joint.mimic[0]}>",
                f"        float physxMimicJoint:rot{token}:gearing = {-joint.mimic[1]:.9g}",
                f"        float physxMimicJoint:rot{token}:offset = {-joint.mimic[2] + 0.0:.9g}",
            ]
            if joint.mimic
            else []
        )
        schemas = (
            f' (\n        prepend apiSchemas = ["PhysxMimicJointAPI:rot{token}"]\n    )'
            if joint.mimic
            else ""
        )
        lines += [
            f'    def PhysicsRevoluteJoint "{joint.name}"{schemas}',
            "    {",
            f'        uniform token physics:axis = "{token}"',
            body,
            f"        quatf physics:localRot0 = {_quat(origin * turn)}",
            f"        quatf physics:localRot1 = {_quat(turn)}",
            f"        float physics:lowerLimit = {np.degrees(joint.lower):.9g}",
            f"        float physics:upperLimit = {np.degrees(joint.upper):.9g}",
            *(
                [f"        float physxJoint:maxJointVelocity = {np.degrees(joint.velocity):.9g}"]
                if joint.velocity
                else []
            ),
            *mimic,
            "    }",
        ]
    lines.append("}")
    path = out_dir / f"{arm}.usda"
    path.write_text("\n".join(lines) + "\n")
    path.write_text(usd_with_hashes(UsdModel.from_file(path), {}).rstrip("\n") + "\n")
    return path


if __name__ == "__main__":
    for name in sys.argv[2:]:
        if name not in XARM_ARMS:
            raise SystemExit(f"{name} is not an xArm; one of {sorted(XARM_ARMS)}")
        logger.info(f"wrote {make_usd(cast('XArmType', name), Path(sys.argv[1]))}")
