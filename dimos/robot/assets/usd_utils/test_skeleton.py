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

from pathlib import Path
import pickle
import threading

import pytest

from dimos.robot.assets.model import UsdModel
from dimos.robot.assets.usd_utils.assets import asset_hash, files_version
from dimos.robot.assets.usd_utils.skeleton import enforce_usd_is_skeleton, usd_skeleton_problems

pytest.importorskip("pxr")

_MESH = """#usda 1.0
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
_MATERIALS = """#usda 1.0
(
    defaultPrim = "skin"
)

def Shader "skin"
{
    asset inputs:file = @skin.png@
}
"""
_JOINTS = """#usda 1.0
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


def _robot(root: Path, body: str, **layers: str) -> UsdModel:
    """A robot whose base layer holds ``body``, beside a mesh layer (with its material and texture) and ``layers``."""
    root.mkdir(parents=True, exist_ok=True)
    (root / "mesh.usda").write_text(_MESH)
    (root / "materials.usda").write_text(_MATERIALS)
    (root / "skin.png").write_bytes(b"png")
    for name, text in layers.items():
        (root / f"{name}.usda").write_text(text)
    base = root / "robot.usda"
    base.write_text(f'#usda 1.0\n(\n    defaultPrim = "robot"\n)\n\n{body}\n')
    return UsdModel.from_file(base)


_BODY = """def Xform "robot" (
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


def _versioned(body: str, prim: str, version: str) -> str:
    """``body`` with ``prim``'s opening parenthesis also declaring ``version``."""
    return body.replace(
        f'"{prim}" (\n', f'"{prim}" (\n        assetInfo = {{ string version = "{version}" }}\n', 1
    )


def test_a_skeleton_whose_prims_declare_their_files_passes(tmp_path: Path) -> None:
    mesh = asset_hash(_MESH.encode())
    model = _robot(tmp_path, _versioned(_BODY, "hull", mesh))

    assert usd_skeleton_problems(model) == []


def test_a_prim_with_no_version_or_a_stale_one_is_told_the_version_to_set(tmp_path: Path) -> None:
    mesh = asset_hash(_MESH.encode())
    (missing,) = usd_skeleton_problems(_robot(tmp_path / "missing", _BODY))
    assert "/robot/hull" in missing and "no assetInfo version" in missing and mesh in missing

    stale = asset_hash(b"an older mesh")
    (problem,) = usd_skeleton_problems(_robot(tmp_path / "stale", _versioned(_BODY, "hull", stale)))
    assert stale in problem and mesh in problem


def test_a_prim_naming_several_files_lists_each_hex_ordered_by_path(tmp_path: Path) -> None:
    hashes = {"/r/b.usdc": asset_hash(b"b"), "/r/a.obj": asset_hash(b"a")}
    assert files_version(hashes) == "sha256:" + ":".join(
        hashes[path].partition(":")[2] for path in ("/r/a.obj", "/r/b.usdc")
    )
    assert files_version({"/r/a.obj": hashes["/r/a.obj"]}) == hashes["/r/a.obj"]

    body = _BODY.replace("@mesh.usda@", "[@mesh.usda@, @skin.png@]")
    version = files_version(
        {
            str(tmp_path / "mesh.usda"): asset_hash(_MESH.encode()),
            str(tmp_path / "skin.png"): asset_hash(b"png"),
        }
    )
    assert usd_skeleton_problems(_robot(tmp_path, _versioned(body, "hull", version))) == []


def test_a_skeleton_layer_inlining_a_mesh_is_refused(tmp_path: Path) -> None:
    inline = _BODY.replace(
        '    def Mesh "hull" (',
        '    def Mesh "inline"\n    {\n        point3f[] points = [(0, 0, 0)]\n'
        '        texCoord2f[] primvars:st = [(0, 0)]\n    }\n\n    def Mesh "hull" (',
    )
    problems = usd_skeleton_problems(_robot(tmp_path, inline))
    assert any("points, primvars:st on /robot/inline" in problem for problem in problems)


def test_time_samples_and_face_subsets_in_a_skeleton_layer(tmp_path: Path) -> None:
    body = _BODY.replace(
        '    def PhysicsFixedJoint "mount"\n    {\n',
        '    def PhysicsFixedJoint "mount"\n    {\n        float x.timeSamples = {0: 1, 1: 2}\n'
        '    }\n\n    def GeomSubset "faces"\n    {\n        int[] indices = [0, 1]\n    }\n\n'
        '    def PhysicsFixedJoint "unused"\n    {\n',
    )
    problems = usd_skeleton_problems(_robot(tmp_path, body))
    assert not any("/robot/mount" in problem for problem in problems), "animation is allowed"
    assert any("indices on /robot/faces" in problem for problem in problems)


def test_a_layer_with_joints_is_skeleton_so_its_prims_declare_and_it_may_not_inline(
    tmp_path: Path,
) -> None:
    joints = _JOINTS.replace(
        '    def PhysicsRevoluteJoint "knee"',
        '    def Mesh "shin" (\n        prepend references = @mesh.usda@\n    )\n    {\n'
        "        point3f[] points = [(0, 0, 0)]\n    }\n\n"
        '    def PhysicsRevoluteJoint "knee"',
    )
    body = _BODY.replace(
        '    def Mesh "hull" (',
        '    def Xform "leg" (\n        prepend references = @joints.usda@\n    )\n    {\n    }\n\n'
        '    def Mesh "hull" (',
    )
    model = _robot(tmp_path, _versioned(body, "hull", asset_hash(_MESH.encode())), joints=joints)
    problems = usd_skeleton_problems(model)

    assert any(
        "joints.usda is a skeleton layer but holds points on /leg/shin" in p for p in problems
    )
    assert any(p.startswith("/robot/leg/shin names") for p in problems)
    # The leg names a skeleton layer, which its version lists too.
    assert any(p.startswith("/robot/leg names") for p in problems)


def test_physics_applied_over_a_prim_whose_geometry_is_an_extra_is_allowed(
    tmp_path: Path,
) -> None:
    physics = (
        '#usda 1.0\n\nover "robot"\n{\n    over "hull" (\n'
        '        prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsCollisionAPI"]\n    )\n'
        "    {\n    }\n}\n"
    )
    model = _robot(tmp_path, _versioned(_BODY, "hull", asset_hash(_MESH.encode())), physics=physics)
    base = tmp_path / "robot.usda"
    base.write_text(base.read_text().replace("(\n", "(\n    subLayers = [@physics.usda@]\n", 1))

    assert usd_skeleton_problems(model) == []


def test_joints_reached_through_an_extra_are_refused(tmp_path: Path) -> None:
    mesh = _MESH.replace("@materials.usda@", "[@materials.usda@, @joints.usda@]")
    model = _robot(tmp_path, _versioned(_BODY, "hull", asset_hash(mesh.encode())), joints=_JOINTS)
    (tmp_path / "mesh.usda").write_text(mesh)

    (problem,) = usd_skeleton_problems(model)
    assert "joints.usda is an extra" in problem and "/leg/knee" in problem


def test_an_extra_sublayered_is_refused_since_no_prim_can_declare_it(tmp_path: Path) -> None:
    model = _robot(tmp_path, _versioned(_BODY, "hull", asset_hash(_MESH.encode())))
    base = tmp_path / "robot.usda"
    base.write_text(base.read_text().replace("(\n", "(\n    subLayers = [@materials.usda@]\n", 1))

    (problem,) = usd_skeleton_problems(model)
    assert "sublayers" in problem and "materials.usda" in problem


def test_a_url_is_skipped(tmp_path: Path) -> None:
    body = _BODY.replace("@mesh.usda@", "[@mesh.usda@, @omniverse://localhost/Robot/arm.usd@]")
    model = _robot(tmp_path, _versioned(body, "hull", asset_hash(_MESH.encode())))
    assert usd_skeleton_problems(model) == []


def test_with_hashes_writes_each_version_and_given_hashes_are_still_checked(
    tmp_path: Path,
) -> None:
    model = _robot(tmp_path, _BODY)
    assert usd_skeleton_problems(model) != []
    hashed = model.with_hashes()
    assert usd_skeleton_problems(UsdModel.from_layer(hashed.usd, model.source_path)) == []

    given = asset_hash(b"what the generator thought the mesh was")
    trusted = model.with_hashes({"mesh.usda": given})
    assert given in trusted.usd
    (problem,) = usd_skeleton_problems(UsdModel.from_layer(trusted.usd, model.source_path))
    assert given in problem and asset_hash(_MESH.encode()) in problem


def test_with_hashes_hashes_once_per_model_pickled_or_not(tmp_path: Path) -> None:
    model = _robot(tmp_path, _BODY).with_hashes()
    original = asset_hash(_MESH.encode())
    assert original in model.usd
    # Changed after the layer was first read: the model keeps what it hashed then, and so does a copy.
    (tmp_path / "mesh.usda").write_text(_MESH + "\n")
    copied = pickle.loads(pickle.dumps(model))
    assert original in model.usd and original in copied.usd


def test_enforce_reports_without_waiting_on_the_report_and_only_on_failure(tmp_path: Path) -> None:
    reported: list[str] = []
    release = threading.Event()

    def on_fail(report: str) -> None:
        release.wait()
        reported.append(report)

    passing = enforce_usd_is_skeleton(_robot(tmp_path / "ok", _BODY).with_hashes(), on_fail)
    failing = enforce_usd_is_skeleton(_robot(tmp_path / "bad", _BODY), on_fail)
    # Returned while on_fail is still blocked: the check runs on a thread of its own.
    assert not failing.done() and reported == []
    release.set()

    assert passing.result() == [] and len(failing.result()) == 1
    (report,) = reported
    assert "robot.usda is not a skeleton USD (1 problem(s))" in report and "/robot/hull" in report


def test_the_usd_itself_is_named_by_its_file_or_as_inline(tmp_path: Path) -> None:
    inline = _BODY.replace(
        '    def Mesh "hull" (',
        '    def Mesh "inline"\n    {\n        point3f[] points = [(0, 0, 0)]\n    }\n\n    def Mesh "hull" (',
    )
    model = _robot(tmp_path, _versioned(inline, "hull", asset_hash(_MESH.encode())))
    (from_file,) = usd_skeleton_problems(model)
    assert from_file.startswith(f"{tmp_path / 'robot.usda'} is a skeleton layer")
    # With no file to resolve from, its mesh is not there either.
    assert (
        "the inline USD is a skeleton layer"
        in usd_skeleton_problems(UsdModel.from_layer(model.usd))[0]
    )


_POINTER = "version https://git-lfs.github.com/spec/v1\noid sha256:{}\nsize {}\n"


def _as_lfs_pointers(monkeypatch: pytest.MonkeyPatch, files: dict[Path, bytes]) -> list[Path]:
    """``files`` left as Git LFS pointers, which a pull (faked here) turns back into their content; the paths pulled."""
    from dimos.robot.assets.usd_utils import lfs

    for path, content in files.items():
        path.write_text(_POINTER.format(asset_hash(content).partition(":")[2], len(content)))
    pulled: list[Path] = []

    def pull(paths: object) -> None:
        for path in paths:  # type: ignore[attr-defined]
            if Path(path) in files and lfs._is_lfs_pointer_file(Path(path)):
                Path(path).write_bytes(files[Path(path)])
                pulled.append(Path(path))

    monkeypatch.setattr(lfs, "pull_lfs_files", pull)
    return pulled


def test_a_nested_layer_left_an_lfs_pointer_is_pulled_before_the_stage_opens_it(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    model = _robot(tmp_path, _versioned(_BODY, "hull", asset_hash(_MESH.encode())))
    # materials.usda is reached only through mesh.usda, itself a pointer until pulled.
    nested = {
        tmp_path / "mesh.usda": _MESH.encode(),
        tmp_path / "materials.usda": _MATERIALS.encode(),
    }
    pulled = _as_lfs_pointers(monkeypatch, nested)

    assert usd_skeleton_problems(model) == []
    assert sorted(pulled) == sorted(nested)


def test_an_untyped_over_inlining_a_mesh_s_arrays_is_refused(tmp_path: Path) -> None:
    legs = """#usda 1.0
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
    body = _BODY.replace(
        '    def Mesh "hull" (',
        '    def Xform "legs" (\n        prepend references = @legs.usda@\n    )\n    {\n'
        '        def Mesh "shell"\n        {\n        }\n    }\n\n    def Mesh "hull" (',
    )
    problems = usd_skeleton_problems(_robot(tmp_path, body, legs=legs))
    assert any("faceVertexIndices, points on /leg/shell" in problem for problem in problems)


def test_with_hashes_given_relative_to_a_relative_usd_are_applied(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    _robot(tmp_path, _BODY)
    monkeypatch.chdir(tmp_path)
    given = asset_hash(b"what the generator thought the mesh was")
    assert given in UsdModel.from_file("robot.usda").with_hashes({"mesh.usda": given}).usd


def test_enforce_completes_its_future_even_when_on_fail_raises(tmp_path: Path) -> None:
    def on_fail(report: str) -> None:
        raise RuntimeError("on_fail broke")

    failing = enforce_usd_is_skeleton(_robot(tmp_path, _BODY), on_fail)
    assert len(failing.result(timeout=30)) == 1
