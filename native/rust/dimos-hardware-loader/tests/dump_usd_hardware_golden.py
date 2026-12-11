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

"""Write the USD fixtures and Python's answers for them (<case>/golden.json), which tests/usd_hardware.rs holds the Rust port to: python dump_usd_hardware_golden.py data/dimos_module_usd_fixtures/usd_hardware, then bin/lfs_push (after deleting data/.lfs/dimos_module_usd_fixtures.tar.gz) and copy the new pointer's oid and size into native/rust/flake.nix."""

from collections.abc import Iterable
import json
from pathlib import Path
import shutil
import sys

from dimos.hardware.hardware_files import HardwareFiles
from dimos.hardware.hardware_module import (
    Mounts,
    hardware_frame_ids,
    hardware_frame_names,
    hardware_usd,
)
from dimos.msgs.geometry_msgs.Transform import Transform
from dimos.robot.assets.model import UsdModel
from dimos.utils.usd_utils.assets import asset_hash, resolve_usd_assets
from dimos.utils.usd_utils.frames import usd_frame_pose, usd_with_frame_names
from dimos.utils.usd_utils.layers import usd_under_namespace
from dimos.utils.usd_utils.skeleton import skeleton_report, usd_skeleton_problems

OUT = Path(sys.argv[1]).absolute()


def rounded(values: Iterable[float]) -> list[float]:
    """9 decimals: the last bit of a normalized quaternion differs across platforms, and the Rust check allows 1e-6."""
    return [round(value, 9) + 0.0 for value in values]


_BODY = '(prepend apiSchemas = ["PhysicsRigidBodyAPI"])'

ARM = f"""#usda 1.0
(defaultPrim = "arm")
def Xform "arm" {{
    def Xform "base" {_BODY} {{
        def Xform "forearm" {_BODY} {{
            double3 xformOp:translate = (0, 0, 0.5)
            uniform token[] xformOpOrder = ["xformOp:translate"]
            def Xform "wrist" {{
                double3 xformOp:translate = (0, 0, 0.1)
                uniform token[] xformOpOrder = ["xformOp:translate"]
            }}
        }}
    }}
    def PhysicsRevoluteJoint "elbow" {{
        uniform token physics:axis = "Z"
        rel physics:body0 = </arm/base>
        rel physics:body1 = </arm/base/forearm>
        point3f physics:localPos0 = (0, 0, 0.5)
        float physics:lowerLimit = -171.88734
        float physics:upperLimit = 171.88734
    }}
}}
"""

CAMERA = f"""#usda 1.0
(defaultPrim = "camera")
def Xform "camera" {{
    def Xform "camera_link" {_BODY} {{
        def Xform "optical" {_BODY} {{
            double3 xformOp:translate = (0.02, 0, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }}
    }}
    def PhysicsFixedJoint "optical_joint" {{
        rel physics:body0 = </camera/camera_link>
        rel physics:body1 = </camera/camera_link/optical>
        point3f physics:localPos0 = (0.02, 0, 0)
    }}
}}
"""

RAISED_CAMERA = CAMERA.replace(
    'def Xform "camera" {',
    'def Xform "camera" {\n    double3 xformOp:translate = (0, 0, 0.03)\n'
    "    quatf xformOp:orient = (0.92387953, 0, 0, 0.38268343)\n"
    '    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]',
)

LINKAGE = f"""#usda 1.0
(defaultPrim = "linkage")
def Xform "linkage" {{
    def Xform "base" {_BODY} {{
        def Xform "a" {_BODY} {{
            def Xform "b" {_BODY} {{
                def Xform "c" {_BODY} {{
                    def Xform "d" {_BODY} {{}}
                }}
            }}
        }}
    }}
    def PhysicsRevoluteJoint "hinge" {{
        uniform token physics:axis = "X"
        rel physics:body0 = </linkage/base>
        rel physics:body1 = </linkage/base/a>
        point3f physics:localPos0 = (0.1, -0.2, 0.3)
        quatf physics:localRot0 = (0.8, 0.4, -0.4, 0.2)
        float physics:lowerLimit = -171.88734
        float physics:upperLimit = 171.88734
    }}
    def PhysicsPrismaticJoint "slide" {{
        uniform token physics:axis = "Y"
        rel physics:body0 = </linkage/base/a>
        rel physics:body1 = </linkage/base/a/b>
        point3f physics:localPos0 = (0, 0.2, 0)
        quatf physics:localRot0 = (0.6, 0, 0.8, 0)
        float physics:lowerLimit = -1
        float physics:upperLimit = 1
    }}
    def PhysicsRevoluteJoint "follower" {{
        uniform token physics:axis = "Z"
        rel physics:body0 = </linkage/base/a/b>
        rel physics:body1 = </linkage/base/a/b/c>
        point3f physics:localPos0 = (0, 0, 0.1)
        quatf physics:localRot0 = (0, 1, 0, 0)
    }}
    def PhysicsFixedJoint "weld" {{
        rel physics:body0 = </linkage/base/a/b/c>
        rel physics:body1 = </linkage/base/a/b/c/d>
        point3f physics:localPos0 = (0.3, 0, 0)
        quatf physics:localRot0 = (0.8, 0, 0.6, 0)
    }}
}}
"""

HEAVY_ARM = ARM.replace(
    '    def PhysicsRevoluteJoint "elbow" {',
    '    def Mesh "shell" {\n        point3f[] points = [(0, 0, 0)]\n    }\n'
    '    def PhysicsRevoluteJoint "elbow" {',
)

TOY = """#usda 1.0
(defaultPrim = "toy")
def Xform "toy" {
    def Xform "base_link" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {
        def Xform "rack" {
            double3 xformOp:translate = (0, 0, 0.1)
            uniform token[] xformOpOrder = ["xformOp:translate"]
            def Xform "cam" {
                double3 xformOp:translate = (0.2, 0, 0)
                uniform token[] xformOpOrder = ["xformOp:translate"]
                def Xform "lens" {
                    quatf xformOp:orient = (0.70710678, 0, 0, 0.70710678)
                    uniform token[] xformOpOrder = ["xformOp:orient"]
                }
            }
        }
    }
    def Xform "spawns" {
        double3 xformOp:translate = (1, 0, 0)
        uniform token[] xformOpOrder = ["xformOp:translate"]
        def Xform "spot" (prepend apiSchemas = ["DimosSpawnAPI"]) {
            double3 xformOp:translate = (0, 2, 0)
            uniform token[] xformOpOrder = ["xformOp:translate"]
        }
    }
}
"""


def rig(joint: str, axis: str = "X", pos1: str = "(0, 0, 0.2)", schemas: str = "") -> str:
    body = '(prepend apiSchemas = ["PhysicsRigidBodyAPI"])'
    return f"""#usda 1.0
(defaultPrim = "rig")
def Xform "rig" {{
    def Xform "base" {body} {{
        def Scope "Geometry" {{
            def Xform "mast" {body} {{
                double3 xformOp:translate = (0, 0, 0.5)
                uniform token[] xformOpOrder = ["xformOp:translate"]
            }}
        }}
    }}
    def Xform "arm" {body} {{
        def {joint} "elbow" {schemas} {{
            uniform token physics:axis = "{axis}"
            rel physics:body0 = </rig/base>
            rel physics:body1 = </rig/arm>
            point3f physics:localPos0 = (0, 0, 1)
            point3f physics:localPos1 = {pos1}
            quatf physics:localRot0 = (1, 0, 0, 0)
            quatf physics:localRot1 = (0.70710678, 0, 0, 0.70710678)
        }}
    }}
}}
"""


LOCKS = '(prepend apiSchemas = ["PhysicsLimitAPI:transZ", "PhysicsLimitAPI:rotX", "PhysicsLimitAPI:rotY"])'

MESH = """#usda 1.0
(
    defaultPrim = "mesh"
)

def Mesh "mesh" (
    prepend references = @materials.usda@
)
{
    point3f[] points = [(0, 0, 0), (1, 0, 0), (0, 1, 0)]
    int[] faceVertexIndices = [0, 1, 2]
    int[] faceVertexCounts = [3]
}
"""
MATERIALS = """#usda 1.0
(
    defaultPrim = "skin"
)

def Shader "skin"
{
    asset inputs:file = @skin.png@
}
"""
JOINTS = """#usda 1.0
(
    defaultPrim = "leg"
)

def Xform "leg" (
    prepend apiSchemas = ["PhysicsRigidBodyAPI"]
)
{
    def PhysicsRevoluteJoint "knee"
    {
    }
}
"""
ROBOT = """def Xform "robot" (
    prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsArticulationRootAPI"]
)
{
    def PhysicsFixedJoint "mount"
    {
    }

    def Mesh "hull" (
        prepend references = @mesh.usda@
    )
    {
    }
}"""
MESH_HASH = asset_hash(MESH.encode())


def robot_layer(body: str, header: str = "") -> str:
    return f'#usda 1.0\n(\n{header}    defaultPrim = "robot"\n)\n\n{body}\n'


def versioned(body: str, prim: str, version: str) -> str:
    return body.replace(
        f'"{prim}" (\n', f'"{prim}" (\n        assetInfo = {{ string version = "{version}" }}\n', 1
    )


def skeleton_files(**layers: str) -> dict[str, str | bytes]:
    return {"mesh.usda": MESH, "materials.usda": MATERIALS, "skin.png": b"png", **layers}


SEVERAL = ROBOT.replace("@mesh.usda@", "[@mesh.usda@, @skin.png@]")
SEVERAL_VERSION = "sha256:" + ":".join(
    digest.partition(":")[2] for digest in (MESH_HASH, asset_hash(b"png"))
)
INLINE = ROBOT.replace(
    '    def Mesh "hull" (',
    '    def Mesh "inline"\n    {\n        point3f[] points = [(0, 0, 0)]\n'
    '        texCoord2f[] primvars:st = [(0, 0)]\n    }\n\n    def Mesh "hull" (',
)
SUBSET = ROBOT.replace(
    '    def PhysicsFixedJoint "mount"\n    {\n',
    '    def PhysicsFixedJoint "mount"\n    {\n        float x.timeSamples = {0: 1, 1: 2}\n'
    '    }\n\n    def GeomSubset "faces"\n    {\n        int[] indices = [0, 1]\n    }\n\n'
    '    def PhysicsFixedJoint "unused"\n    {\n',
)
SHIN_JOINTS = JOINTS.replace(
    '    def PhysicsRevoluteJoint "knee"',
    '    def Mesh "shin" (\n        prepend references = @mesh.usda@\n    )\n    {\n'
    "        point3f[] points = [(0, 0, 0)]\n    }\n\n"
    '    def PhysicsRevoluteJoint "knee"',
)
WITH_LEG = ROBOT.replace(
    '    def Mesh "hull" (',
    '    def Xform "leg" (\n        prepend references = @joints.usda@\n    )\n    {\n    }\n\n'
    '    def Mesh "hull" (',
)
PHYSICS_OVER = (
    '#usda 1.0\n\nover "robot"\n{\n    over "hull" (\n'
    '        prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"]\n    )\n'
    "    {\n    }\n}\n"
)
MESH_TO_JOINTS = MESH.replace("@materials.usda@", "[@materials.usda@, @joints.usda@]")
URL = ROBOT.replace("@mesh.usda@", "[@mesh.usda@, @omniverse://localhost/Robot/arm.usd@]")
LEGS = """#usda 1.0
(
    defaultPrim = "leg"
)

def Xform "leg" (
    prepend apiSchemas = ["PhysicsRigidBodyAPI"]
)
{
    over "shell"
    {
        point3f[] points = [(0, 0, 0)]
        int[] faceVertexIndices = [0]
    }
}
"""
WITH_LEGS = ROBOT.replace(
    '    def Mesh "hull" (',
    '    def Xform "legs" (\n        prepend references = @legs.usda@\n    )\n    {\n'
    '        def Mesh "shell"\n        {\n        }\n    }\n\n    def Mesh "hull" (',
)
GIVEN = asset_hash(b"what the generator thought the mesh was")
PART = '#usda 1.0\n(defaultPrim = "part")\ndef Xform "part" {}\n'
ARM_ON_PART = ARM.replace(
    'def Xform "arm" {', 'def Xform "arm" (prepend references = @part.usda@) {'
)

WRIST = "arm/base/forearm/wrist"

# Each case: its files (the USD is "robot.usda" when "usd" is not inline), how the module is set up.
CASES: list[dict] = [
    {"name": "arm", "inline": ARM, "mounts": {"wrist": WRIST}},
    {"name": "arm_namespaced", "inline": ARM, "mounts": {"wrist": WRIST}, "namespace": "left"},
    {
        "name": "arm_roles",
        "inline": ARM,
        "mounts": {"hand": WRIST},
        "local": {"forearm_link": "arm/base/forearm", "root": "arm"},
        "namespace": "robots/left",
    },
    {
        "name": "camera_attached",
        "inline": CAMERA,
        "namespace": "wrist",
        "attached_to": "wrist",
        "local": {"optical_frame": "camera/camera_link/optical"},
    },
    {
        "name": "camera_raised_attached",
        "inline": RAISED_CAMERA,
        "namespace": "arm/wrist",
        "attached_to": "wrist",
    },
    {"name": "linkage", "inline": LINKAGE, "namespace": "robot"},
    {
        "name": "toy",
        "inline": TOY,
        "local": {"front_camera": "toy/base_link/rack/cam"},
        "mounts": {"lens": "toy/base_link/rack/cam/lens"},
        "namespace": "toy_ns",
    },
    {"name": "rig_fixed", "inline": rig("PhysicsFixedJoint")},
    {"name": "rig_revolute_anchored", "inline": rig("PhysicsRevoluteJoint")},
    {"name": "rig_revolute_y", "inline": rig("PhysicsRevoluteJoint", "Y", "(0, 0, 0)")},
    {"name": "rig_planar", "inline": rig("PhysicsJoint", schemas=LOCKS)},
    {"name": "heavy_arm", "inline": HEAVY_ARM},
    {
        "name": "arm_on_part",
        "files": {"robot/part.usda": PART, "robot/robot.usda": ARM_ON_PART},
        "usd": "robot/robot.usda",
        "mounts": {"wrist": WRIST},
        "namespace": "left",
    },
    {"name": "arm_on_gone_part", "files": {"robot.usda": ARM_ON_PART}, "usd": "robot.usda"},
    {
        "name": "skel_ok",
        "files": skeleton_files(**{"robot.usda": robot_layer(versioned(ROBOT, "hull", MESH_HASH))}),
    },
    {"name": "skel_no_version", "files": skeleton_files(**{"robot.usda": robot_layer(ROBOT)})},
    {
        "name": "skel_stale_version",
        "files": skeleton_files(
            **{"robot.usda": robot_layer(versioned(ROBOT, "hull", asset_hash(b"an older mesh")))}
        ),
    },
    {
        "name": "skel_several_files",
        "files": skeleton_files(
            **{"robot.usda": robot_layer(versioned(SEVERAL, "hull", SEVERAL_VERSION))}
        ),
    },
    {"name": "skel_inline_mesh", "files": skeleton_files(**{"robot.usda": robot_layer(INLINE)})},
    {"name": "skel_subset", "files": skeleton_files(**{"robot.usda": robot_layer(SUBSET)})},
    {
        "name": "skel_joints_layer",
        "files": skeleton_files(
            **{
                "joints.usda": SHIN_JOINTS,
                "robot.usda": robot_layer(versioned(WITH_LEG, "hull", MESH_HASH)),
            }
        ),
    },
    {
        "name": "skel_physics_over",
        "files": skeleton_files(
            **{
                "physics.usda": PHYSICS_OVER,
                "robot.usda": robot_layer(
                    versioned(ROBOT, "hull", MESH_HASH), "    subLayers = [@physics.usda@]\n"
                ),
            }
        ),
        "namespace": "",
    },
    {
        "name": "skel_joints_through_extra",
        "files": {
            **skeleton_files(),
            "joints.usda": JOINTS,
            "mesh.usda": MESH_TO_JOINTS,
            "robot.usda": robot_layer(
                versioned(ROBOT, "hull", asset_hash(MESH_TO_JOINTS.encode()))
            ),
        },
    },
    {
        "name": "skel_extra_sublayered",
        "files": skeleton_files(
            **{
                "robot.usda": robot_layer(
                    versioned(ROBOT, "hull", MESH_HASH), "    subLayers = [@materials.usda@]\n"
                )
            }
        ),
    },
    {
        "name": "skel_url",
        "files": skeleton_files(**{"robot.usda": robot_layer(versioned(URL, "hull", MESH_HASH))}),
    },
    {
        "name": "skel_given_hashes",
        "files": skeleton_files(**{"robot.usda": robot_layer(ROBOT)}),
        "usd_hashes": {"mesh.usda": GIVEN},
        "namespace": "robot_ns",
    },
    {
        "name": "skel_untyped_over",
        "files": skeleton_files(**{"legs.usda": LEGS, "robot.usda": robot_layer(WITH_LEGS)}),
    },
    {"name": "skel_inline_no_root", "inline": robot_layer(versioned(INLINE, "hull", MESH_HASH))},
]

# The skeleton USDs that are not on disk are opened inline beside it (UsdModel.from_layer with a source).
for case in CASES:
    case.setdefault("files", {})
    if "inline" not in case and "usd" not in case:
        case["usd"] = "robot.usda"
    case.setdefault("local", {})
    case.setdefault("mounts", {})
    case.setdefault("namespace", "")
    case.setdefault("attached_to", None)
    case.setdefault("usd_hashes", {})


def placeholder(text: str, root: Path) -> str:
    return text.replace(str(root), "{root}")


def answers(case: dict, root: Path) -> dict:
    if "inline" in case:
        usd = UsdModel.from_layer(case["inline"])
    else:
        usd = UsdModel.from_file(root / case["usd"])
    local, namespace = case["local"], case["namespace"]
    mounts = Mounts(**case["mounts"])
    named = hardware_usd(usd, local, mounts)
    out: dict = {"top_frame": usd.top_frame}
    out["tf_frames"] = sorted(named.tf_frames)
    out["tf_edges"] = [list(edge) for edge in named.tf_edges]
    out["static_transforms"] = [
        [edge.parent, edge.child, rounded(edge.translation), rounded(edge.rotation)]
        for edge in named.static_transforms()
    ]
    frames = hardware_frame_ids(usd, local, namespace, mounts)
    out["frame_ids"] = frames
    edges = {(frames[parent], frames[child]) for parent, child in named.tf_edges}
    if case["attached_to"] is not None:
        edges.add((namespace, frames[usd.top_frame]))
        mount = Transform.from_matrix(
            usd_frame_pose(usd.usd, usd.top_frame, usd.asset_root),
            frame_id=namespace,
            child_frame_id=frames[usd.top_frame],
        )
        out["mount_edge"] = [
            mount.frame_id,
            mount.child_frame_id,
            rounded([mount.translation.x, mount.translation.y, mount.translation.z]),
            rounded([mount.rotation.x, mount.rotation.y, mount.rotation.z, mount.rotation.w]),
        ]
    else:
        out["mount_edge"] = None
    out["edge_ids"] = sorted(list(edge) for edge in edges)
    base = usd.with_hashes(case["usd_hashes"]) if case["usd_hashes"] else usd
    out["hashed_usd"] = base.usd if case["usd_hashes"] else None
    problems = usd_skeleton_problems(base)
    out["skeleton_problems"] = [placeholder(problem, root) for problem in problems]
    out["skeleton_report"] = placeholder(skeleton_report(usd, problems), root) if problems else None
    source = usd.source_path
    asset_root = str(source.absolute().parent) if source is not None else ""
    names = hardware_frame_names(usd, local, mounts)
    try:
        layer = usd_with_frame_names(
            resolve_usd_assets(base.usd, asset_root),
            namespace,
            {frame: frames[frame] for frame, name in names.items() if name != frame},
            asset_root or None,
        )
        files = HardwareFiles(usd_under_namespace(layer, namespace, asset_root or None))
        out["files"] = {
            "uris": {
                uri: placeholder(str(path), root) for uri, path in sorted(files._files.items())
            },
            "root_usda": files.announcement().data.decode(),
        }
    except Exception as error:
        out["files"] = {"error": placeholder(str(error), root)}
    return out


def main() -> None:
    for case in CASES:
        shutil.rmtree(OUT / case["name"], ignore_errors=True)
    for case in CASES:
        root = OUT / case["name"]
        root.mkdir(parents=True)
        for name, content in case["files"].items():
            path = root / name
            path.parent.mkdir(parents=True, exist_ok=True)
            if isinstance(content, bytes):
                path.write_bytes(content)
            else:
                path.write_text(content)
        golden = {
            "name": case["name"],
            "inline": case.get("inline"),
            "usd": case.get("usd"),
            "local": case["local"],
            "mounts": case["mounts"],
            "namespace": case["namespace"],
            "attached_to": case["attached_to"],
            "usd_hashes": case["usd_hashes"],
            "expect": answers(case, root),
        }
        (root / "golden.json").write_text(json.dumps(golden, indent=2, sort_keys=True) + "\n")
    print(f"wrote {len(CASES)} cases to {OUT}")


main()
