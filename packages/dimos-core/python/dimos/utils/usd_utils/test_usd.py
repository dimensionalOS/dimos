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

from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

pytest.importorskip("pxr")

from pxr import Sdf, Usd, UsdPhysics

from dimos.robot.assets.model import UsdModel
from dimos.utils.usd_utils.assets import (
    layer_asset_paths,
    names_files,
    publish_usd_assets,
    referenced_asset_paths,
    resolve_usd_assets,
)
from dimos.utils.usd_utils.frames import (
    usd_frame_edges,
    usd_frame_names,
    usd_with_frame_names,
    world_frame_prims,
)
from dimos.utils.usd_utils.joints import rigid_body_root, usd_joints, weld
from dimos.utils.usd_utils.layers import usd_moved_under, usd_under_namespace
from dimos.utils.usd_utils.pxr import load_pxr, open_stage


def _layer(usd: str) -> Any:
    layer = Sdf.Layer.CreateAnonymous(".usda")
    assert layer.ImportFromString(usd)
    return layer


def _stage(usd: str) -> Any:
    return Usd.Stage.Open(_layer(usd))


def _pose(rotation: Any, xyz: Any) -> Any:
    pose = np.eye(4)
    pose[:3, :3], pose[:3, 3] = rotation.as_matrix(), xyz
    return pose


_TOY = """#usda 1.0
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


def test_spawn_points_and_named_prims_are_frames_on_the_nearest_frame_above() -> None:
    assert usd_frame_names(_TOY) == {"toy", "toy/base_link", "toy/spawns/spot"}
    cam, lens = "toy/base_link/rack/cam", "toy/base_link/rack/cam/lens"
    assert usd_frame_names(_TOY, named=[cam, lens]) == {
        "toy",
        "toy/base_link",
        "toy/spawns/spot",
        cam,
        lens,
    }
    edges = {
        (parent, child): pose for parent, child, pose in usd_frame_edges(_TOY, named=[cam, lens])
    }
    assert set(edges) == {
        ("toy", "toy/base_link"),
        ("toy", "toy/spawns/spot"),
        ("toy/base_link", cam),
        (cam, lens),
    }
    # Through the grouping prims between, which are no frames.
    np.testing.assert_allclose(edges["toy", "toy/spawns/spot"][:3, 3], [1, 2, 0])
    np.testing.assert_allclose(edges["toy/base_link", cam][:3, 3], [0.2, 0, 0.1])
    np.testing.assert_allclose(
        edges[cam, lens], _pose(Rotation.from_euler("z", 90, degrees=True), (0, 0, 0)), atol=1e-6
    )
    # As provided (root.usda), a named prim is a frame by its DimosFramesAPI rel.
    provided = usd_with_frame_names(_TOY, "robot", {cam: "robot/front_camera"})
    assert cam in usd_frame_names(provided)
    named = UsdModel.from_layer(_TOY).with_named_frames([cam])
    (edge,) = (e for e in named.static_transforms() if e.child == cam)
    assert (edge.parent, edge.translation) == ("toy/base_link", pytest.approx((0.2, 0.0, 0.1)))


def test_a_weld_holds_a_prim_where_it_stands_to_the_body_above_its_mount() -> None:
    stage = _stage(
        _TOY.replace(
            'def Xform "lens" {',
            'def Xform "lidar" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {\n'
            'double3 xformOp:translate = (0, 0, 0.05)\nuniform token[] xformOpOrder = ["xformOp:translate"]\n}\n'
            'def Xform "lens" {',
        ).replace(
            'def Xform "spot" (prepend apiSchemas = ["DimosSpawnAPI"]) {',
            'def Xform "spot" (prepend apiSchemas = ["DimosSpawnAPI"]) {\n'
            'def Xform "crate" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]) {\n}',
        )
    )
    on_body = weld(stage, "toy/base_link/rack/cam", "toy/base_link/rack/cam/lidar")
    assert _targets(on_body, "physics:body0") == ["/toy/base_link"]
    assert _targets(on_body, "physics:body1") == ["/toy/base_link/rack/cam/lidar"]
    assert tuple(on_body.GetAttribute("physics:localPos0").Get()) == pytest.approx((0.2, 0, 0.15))
    on_world = weld(stage, "toy/spawns/spot", "toy/spawns/spot/crate")
    assert _targets(on_world, "physics:body0") == []
    assert tuple(on_world.GetAttribute("physics:localPos0").Get()) == pytest.approx((1, 2, 0))


def _rig(joint: str, axis: str = "X", pos1: str = "(0, 0, 0.2)", schemas: str = "") -> str:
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


def test_a_joint_excluded_from_articulation_closes_a_loop_and_is_no_edge() -> None:
    # The elbow holds the arm off the base; a second joint from the mast closes the loop.
    closer = """
    def PhysicsFixedJoint "closer" {
        bool physics:excludeFromArticulation = 1
        rel physics:body0 = </rig/base/Geometry/mast>
        rel physics:body1 = </rig/arm>
    }
"""
    rig = _rig("PhysicsFixedJoint").replace('def Xform "arm"', closer + '    def Xform "arm"', 1)
    parents = [joint.parent_link for joint in usd_joints(rig) if joint.child_link == "rig/arm"]
    assert parents == ["rig/base"]


def _arm_pose(joints: Any, angle: float) -> Any:
    by_child = {joint.child_link: joint for joint in joints}
    pose, link = np.eye(4), "rig/arm"
    while link in by_child:
        joint = by_child[link]
        pose = joint.parent_from_child(angle if joint.type != "fixed" else 0.0) @ pose
        link = joint.parent_link
    return pose


def test_a_usd_joint_turns_about_its_anchor_and_axis_and_loose_bodies_are_fixed() -> None:
    # base_from_joint @ motion @ inverse(arm_from_joint), straight from UsdPhysics.
    base_from_joint = _pose(Rotation.identity(), (0, 0, 1))
    joint_from_arm = np.linalg.inv(_pose(Rotation.from_euler("z", np.pi / 2), (0, 0, 0.2)))
    for joint, angles in (
        ("PhysicsFixedJoint", (0.0,)),
        ("PhysicsRevoluteJoint", (0.0, 0.7, -1.3)),
    ):
        joints = usd_joints(_rig(joint))
        for angle in angles:
            motion = _pose(Rotation.from_rotvec([angle, 0, 0]), (0, 0, 0))
            expected = base_from_joint @ motion @ joint_from_arm
            np.testing.assert_allclose(_arm_pose(joints, angle), expected, atol=1e-6)

    # The axis token is in the joint frame; localRot1 turns it into the child's frame.
    elbow = next(joint for joint in usd_joints(_rig("PhysicsRevoluteJoint", "Y", "(0, 0, 0)")))
    np.testing.assert_allclose(
        elbow.axis, Rotation.from_euler("z", np.pi / 2).apply([0, 1, 0]), atol=1e-6
    )

    # A floating joint locked out of its plane is planar.
    locks = '(prepend apiSchemas = ["PhysicsLimitAPI:transZ", "PhysicsLimitAPI:rotX", "PhysicsLimitAPI:rotY"])'
    planar_rig = _rig("PhysicsJoint", schemas=locks)
    (planar, *_) = usd_joints(planar_rig)
    assert planar.type == "planar"
    # Like a floating joint, it has no single position, so tf holds no moving edge for it.
    model = UsdModel.from_layer(planar_rig)
    assert "rig/arm" in model.tf_frames and not model.moving_transforms()

    # A nested body no joint holds is fixed where it sits, even through a scope.
    rig = _rig("PhysicsFixedJoint")
    mast = "rig/base/Geometry/mast"
    nested = next(joint for joint in usd_joints(rig) if joint.child_link == mast)
    assert (nested.type, nested.parent_link) == ("fixed", "rig/base")
    np.testing.assert_allclose(nested.origin_xyz, (0, 0, 0.5), atol=1e-9)
    assert rigid_body_root(rig) == "rig/base"
    # A frame is named by its prim path through any scope on the way.
    assert {"rig/base/Geometry", mast} <= usd_frame_names(rig)
    edges = {(parent, child): pose for parent, child, pose in usd_frame_edges(rig)}
    assert {("rig/base", "rig/base/Geometry"), ("rig/base/Geometry", mast)} <= set(edges)
    assert edges["rig/base/Geometry", mast][2, 3] == pytest.approx(0.5)


_ROOT = "/robots/arm"

_EVERY_KIND_OF_ASSET = """#usda 1.0
(defaultPrim = "arm"
    subLayers = [@lights.usda@ (offset = 7)])
def Xform "arm" (
    append references = @appended.usda@</clip> (offset = 3; scale = 2; customData = {string take = "b"})
    prepend payload = @payload.usda@ (offset = 5)
) {
    asset[] textures = [@albedo.png@, @normal.png@]
}
"""

_EVERY_KIND_OF_FILE = {"lights.usda", "appended.usda", "payload.usda", "albedo.png", "normal.png"}


def _targets(prim: Any, relationship: str) -> list[str]:
    return [str(target) for target in prim.GetRelationship(relationship).GetTargets()]


def test_every_kind_of_asset_is_listed_resolved_and_published(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    assert referenced_asset_paths(_EVERY_KIND_OF_ASSET) == _EVERY_KIND_OF_FILE
    resolved = resolve_usd_assets(_EVERY_KIND_OF_ASSET, _ROOT)
    assert referenced_asset_paths(resolved) == {
        str(Path(_ROOT) / name) for name in _EVERY_KIND_OF_FILE
    }
    published, public = publish_usd_assets(_EVERY_KIND_OF_ASSET)
    assert set(public.values()) == _EVERY_KIND_OF_FILE
    assert referenced_asset_paths(published) == set(public)
    assert not [name for name in public if name.startswith("/") or ".." in name.split("/")]
    assert list(_layer(resolved).subLayerPaths) == [f"{_ROOT}/lights.usda"]

    # A moved arc keeps its timing and custom data.
    for moved in (resolved, published):
        layer = _layer(moved)
        assert layer.subLayerOffsets[0].offset == 7
        prim = layer.GetPrimAtPath("/arm")
        (reference,) = prim.referenceList.appendedItems
        assert reference.assetPath != "appended.usda", "the reference did not move at all"
        assert (reference.layerOffset.offset, reference.layerOffset.scale) == (3, 2)
        assert (dict(reference.customData), str(reference.primPath)) == ({"take": "b"}, "/clip")
        (payload,) = prim.payloadList.prependedItems
        assert payload.assetPath != "payload.usda", "the payload did not move at all"
        assert payload.layerOffset.offset == 5

    # A deleted reference is not a file the layer needs, but it still moves.
    deleting = '#usda 1.0\n\ndef Xform "arm" (\n    delete references = @gone.usda@\n)\n{\n}\n'
    assert referenced_asset_paths(deleting) == set()
    deleting_layer = _layer(resolve_usd_assets(deleting, _ROOT))
    deleted = deleting_layer.GetPrimAtPath("/arm")
    assert [arc.assetPath for arc in deleted.referenceList.deletedItems] == [f"{_ROOT}/gone.usda"]

    # Assets already in place are left alone, without a list editor per arc.
    def opened(spec: Any) -> None:
        pytest.fail(f"opened a list editor on {spec.path}")

    for name in ("referenceList", "payloadList"):
        monkeypatch.setattr(Sdf.PrimSpec, name, property(opened))
    assert resolve_usd_assets(resolved, _ROOT) == resolved


@pytest.mark.parametrize(
    "body",
    [
        "(subLayers = [@lights.usda@])\n",
        'def Xform "arm" (prepend references = @arm.usda@) {}\n',
        'def Xform "arm" (append payload = @arm.usda@) {}\n',
        'def Xform "arm" (assetInfo = {asset identifier = @arm.obj@}) {}\n',
        'def Shader "paint" {\n    asset inputs:file = @albedo.png@\n}\n',
        'def Shader "paint" {\n    asset inputs:file.timeSamples = {1: @albedo.png@}\n}\n',
        'def Xform "arm" (\n    variants = {string v = "a"}\n    prepend variantSets = "v"\n)\n'
        '{\n    variantSet "v" = {\n        "b" (prepend references = @arm.usda@) {\n        }\n    }\n}\n',
        'def Xform "arm" (delete references = @gone.usda@) {}\n',
        'def Mesh "body" {\n    point3f[] points = [(0, 0, 0)]\n}\n',
    ],
)
def test_a_layer_file_names_files_exactly_when_it_needs_one(tmp_path: Path, body: str) -> None:
    usd = f"#usda 1.0\n{body}"
    path = tmp_path / "layer.usda"
    path.write_text(usd)
    pxr = load_pxr()
    assert names_files(pxr, str(path)) == bool(layer_asset_paths(pxr, _layer(usd)))


_BOUND_ARM = """#usda 1.0
(defaultPrim = "arm"
    upAxis = "Z")
def Xform "arm" {
    def Xform "base" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "MaterialBindingAPI"]) {
        rel material:binding = </Looks/paint>
        float level.connect = </arm/tip.level>
    }
    def Xform "tip" (prepend apiSchemas = ["PhysicsRigidBodyAPI"]
        prepend references = </arm/base>) {
        float level
    }
    def PhysicsFixedJoint "weld" {
        rel physics:body0 = </arm/base>
        rel physics:body1 = </arm/tip>
    }
}
def Scope "Looks" {
    def Material "paint" {}
}
"""


@pytest.mark.parametrize("namespace", ["left", "fleet/robot0", "arm"])
def test_a_layer_nested_under_a_namespace_names_each_frame_as_on_tf(namespace: str) -> None:
    nested = usd_under_namespace(_BOUND_ARM, namespace)
    stage = _stage(nested)

    under = {f"{namespace}/{frame}" for frame in usd_frame_names(_BOUND_ARM)}
    ancestors = {"/".join(namespace.split("/")[: n + 1]) for n in range(namespace.count("/") + 1)}
    assert usd_frame_names(nested) == under | ancestors
    assert str(stage.GetDefaultPrim().GetPath()) == f"/{namespace.partition('/')[0]}"
    assert stage.GetMetadata("upAxis") == "Z"
    base = stage.GetPrimAtPath(f"/{namespace}/arm/base")
    assert _targets(base, "material:binding") == [f"/{namespace}/Looks/paint"]
    assert [str(c) for c in base.GetAttribute("level").GetConnections()] == [
        f"/{namespace}/arm/tip.level"
    ]
    weld = stage.GetPrimAtPath(f"/{namespace}/arm/weld")
    assert _targets(weld, "physics:body1") == [f"/{namespace}/arm/tip"]
    tip = stage.GetPrimAtPath(f"/{namespace}/arm/tip")
    assert tip.HasAPI(UsdPhysics.RigidBodyAPI), "the internal reference still composes"
    assert not stage.GetPrimAtPath("/arm/base") or namespace == "arm"


def test_a_namespaced_layer_moves_anywhere_and_its_frames_keep_their_tf_ids() -> None:
    assert usd_under_namespace(_BOUND_ARM, "") == _BOUND_ARM
    with pytest.raises(ValueError, match="'2nd' starts with '2'"):
        usd_under_namespace(_BOUND_ARM, "fleet/2nd")
    with pytest.raises(ValueError, match="with sublayers"):
        usd_under_namespace('#usda 1.0\n(subLayers = [@parts.usda@])\ndef Xform "arm" {}\n', "left")

    named = usd_with_frame_names(_BOUND_ARM, "fleet/robot0", {"arm/tip": "fleet/robot0/tip"})
    served = usd_under_namespace(named, "fleet/robot0")
    prims = world_frame_prims(open_stage(served))
    assert prims["fleet/robot0/tip"] == "fleet/robot0/arm/tip"
    for under in ("room/spot", "left"):
        moved = usd_moved_under(served, "fleet/robot0", under)
        stage = _stage(moved)
        assert not stage.GetPrimAtPath("/fleet")
        assert str(stage.GetDefaultPrim().GetPath()) == f"/{under.partition('/')[0]}"
        weld = stage.GetPrimAtPath(f"/{under}/arm/weld")
        assert _targets(weld, "physics:body1") == [f"/{under}/arm/tip"]
        assert stage.GetPrimAtPath(f"/{under}/arm/tip").HasAPI(UsdPhysics.RigidBodyAPI)
        prims = world_frame_prims(open_stage(moved))
        assert prims["fleet/robot0/tip"] == f"{under}/arm/tip"
        assert prims["fleet/robot0/arm/base"] == f"{under}/arm/base"
        assert "fleet/robot0/arm/tip" not in prims
