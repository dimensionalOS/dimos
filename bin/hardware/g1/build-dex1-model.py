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

"""Build the Dex1 skeleton and mesh layers from a pinned Unitree ROS checkout.

Usage: python bin/hardware/g1/build-dex1-model.py /path/to/unitree_ros
The G1-specific description is authoritative: the standalone Dex1 description
has different masses, origins and limits and must not be substituted.
"""

import argparse
import json
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics
from scipy.spatial.transform import Rotation
import trimesh

from dimos.robot.assets.model import UsdModel

REVISION = "de7f712acbe0b9dde77ca4e1c35183396c2a9b82"
OUTPUT = Path(__file__).resolve().parents[3] / "dimos/hardware/end_effectors/unitree/dex1/assets"
WRISTS = Path(__file__).resolve().parents[3] / "dimos/robot/unitree/g1/assets/dex1_wrists.json"


def write_wrists(robot: ET.Element) -> None:
    """Keep the bare wrist inertia used by the mounted G1 variant reproducible."""
    wrists = {}
    for side in ("left", "right"):
        inertial = robot.find(f"link[@name='{side}_wrist_yaw_link']/inertial")
        if inertial is None:
            raise ValueError(f"Missing {side} wrist inertia")
        wrists[side] = {element.tag: element.attrib for element in inertial}
    WRISTS.parent.mkdir(parents=True, exist_ok=True)
    WRISTS.write_text(
        json.dumps(
            {
                "repository": "https://github.com/unitreerobotics/unitree_ros",
                "revision": REVISION,
                "description": "robots/g1_description/g1_29dof_mode_15_with_dex1_1.urdf",
                "wrists": wrists,
            },
            indent=2,
        )
        + "\n"
    )


def build(checkout: Path) -> None:
    revision = subprocess.check_output(
        ["git", "-C", str(checkout), "rev-parse", "HEAD"], text=True
    ).strip()
    if revision != REVISION:
        raise ValueError(f"Expected Unitree revision {REVISION}, got {revision}")
    source = checkout / "robots/g1_description"
    robot = ET.parse(source / "g1_29dof_mode_15_with_dex1_1.urdf").getroot()
    write_wrists(robot)
    OUTPUT.mkdir(parents=True, exist_ok=True)
    (OUTPUT / "dex1.usda").unlink(missing_ok=True)
    stage = Usd.Stage.CreateNew(str(OUTPUT / "dex1.usda"))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, "/dex1")
    stage.SetDefaultPrim(root.GetPrim())
    # Wrist-to-tool translation is supplied by the G1 mount, not applied twice.
    meshes: dict[Path, Path] = {}
    for part in ("base", "finger_1", "finger_2"):
        vendor_name = (
            "left_dex1_base_link" if part == "base" else f"left_dex1_finger_link_{part[-1]}"
        )
        link = robot.find(f"link[@name='{vendor_name}']")
        if link is None:
            raise ValueError(f"Missing vendor link {vendor_name}")
        path = "/dex1/base" if part == "base" else f"/dex1/base/{part}"
        body = UsdGeom.Xform.Define(stage, path)
        UsdPhysics.RigidBodyAPI.Apply(body.GetPrim())
        inertial = link.find("inertial")
        assert inertial is not None
        mass, origin, tensor = (inertial.find(name) for name in ("mass", "origin", "inertia"))
        assert mass is not None and origin is not None and tensor is not None
        a = {name: float(value) for name, value in tensor.attrib.items()}
        matrix = np.array(
            [
                [a["ixx"], a["ixy"], a["ixz"]],
                [a["ixy"], a["iyy"], a["iyz"]],
                [a["ixz"], a["iyz"], a["izz"]],
            ]
        )
        diagonal, axes = np.linalg.eigh(matrix)
        if np.linalg.det(axes) < 0:
            axes[:, 0] *= -1
        x, y, z, w = Rotation.from_matrix(axes).as_quat()
        physics = UsdPhysics.MassAPI.Apply(body.GetPrim())
        physics.CreateMassAttr(float(mass.attrib["value"]))
        physics.CreateCenterOfMassAttr(Gf.Vec3f(*map(float, origin.attrib["xyz"].split())))
        physics.CreateDiagonalInertiaAttr(Gf.Vec3f(*map(float, diagonal)))
        physics.CreatePrincipalAxesAttr(Gf.Quatf(float(w), Gf.Vec3f(float(x), float(y), float(z))))
        for kind in ("visual", "collision"):
            geometry = link.find(f"{kind}/geometry/mesh")
            assert geometry is not None
            # The base uses one mesh with distinct visual and collision prim properties.
            mesh_path = source / geometry.attrib["filename"]
            if mesh_path not in meshes:
                mesh = trimesh.load_mesh(mesh_path)
                mesh_file = OUTPUT / f"{part}_{kind}.usdc"
                mesh_file.unlink(missing_ok=True)
                mesh_stage = Usd.Stage.CreateNew(str(mesh_file))
                usd_mesh = UsdGeom.Mesh.Define(mesh_stage, "/mesh")
                mesh_stage.SetDefaultPrim(usd_mesh.GetPrim())
                usd_mesh.CreatePointsAttr(mesh.vertices.tolist())
                usd_mesh.CreateFaceVertexCountsAttr([3] * len(mesh.faces))
                usd_mesh.CreateFaceVertexIndicesAttr(mesh.faces.flatten().tolist())
                usd_mesh.CreateSubdivisionSchemeAttr("none")
                mesh_stage.GetRootLayer().Save()
                meshes[mesh_path] = mesh_file
            shape = stage.DefinePrim(f"{path}/{kind}", "Mesh")
            shape.GetReferences().AddReference(meshes[mesh_path].name)
            if kind == "collision":
                UsdPhysics.CollisionAPI.Apply(shape)
                UsdPhysics.MeshCollisionAPI.Apply(shape).CreateApproximationAttr("convexHull")
                UsdGeom.Imageable(shape).CreatePurposeAttr("guide")
        if part == "base":
            continue
        number = part[-1]
        joint = UsdPhysics.PrismaticJoint.Define(stage, f"/dex1/{part}_joint")
        joint.CreateBody0Rel().SetTargets([Sdf.Path("/dex1/base")])
        joint.CreateBody1Rel().SetTargets([Sdf.Path(path)])
        joint.CreateAxisAttr("Y")
        if number == "1":
            # USD uses positive principal axes; rotate both joint frames for -Y.
            rotation = Gf.Quatf(0, Gf.Vec3f(0, 0, 1))
            joint.CreateLocalRot0Attr(rotation)
            joint.CreateLocalRot1Attr(rotation)
        joint.CreateLowerLimitAttr(-0.02)
        joint.CreateUpperLimitAttr(0.0245)
        if number == "2":
            joint.GetPrim().AddAppliedSchema("MjcEqualityJointAPI")
            joint.GetPrim().CreateRelationship("newton:mimicJoint").SetTargets(
                [Sdf.Path("/dex1/finger_1_joint")]
            )
            joint.GetPrim().CreateAttribute("newton:mimicCoef0", Sdf.ValueTypeNames.Float).Set(0.0)
            joint.GetPrim().CreateAttribute("newton:mimicCoef1", Sdf.ValueTypeNames.Float).Set(1.0)
        drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "linear")
        drive.CreateTypeAttr("force")
        drive.CreateStiffnessAttr(1000.0)
        drive.CreateDampingAttr(10.0)
        drive.CreateMaxForceAttr(20.0)
    stage.GetRootLayer().Save()
    hashed = UsdModel.from_file(OUTPUT / "dex1.usda").with_hashes()
    (OUTPUT / "dex1.usda").write_text(hashed.usd)
    shutil.copyfile(checkout / "LICENSE", OUTPUT / "LICENSE.unitree")
    (OUTPUT / "provenance.json").write_text(
        json.dumps(
            {
                "repository": "https://github.com/unitreerobotics/unitree_ros",
                "revision": REVISION,
                "description": "robots/g1_description/g1_29dof_mode_15_with_dex1_1.urdf",
                "mount_translation_m": [0.0415, 0.0, 0.0],
                "finger_mapping": "linear interpolation of vendor endpoints; physical aperture calibration unmeasured",
                "simulation_drives": "1000 N/m, 10 N s/m, force limited to vendor 20 N; not identified from hardware",
            },
            indent=2,
        )
        + "\n"
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("checkout", type=Path)
    build(parser.parse_args().checkout)
