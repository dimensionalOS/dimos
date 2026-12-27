# Copyright 2025-2026 Dimensional Inc.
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

import json
from pathlib import Path
from typing import Any

import pytest

from dimos.simulation.scene_assets.spec import (
    ARTIFACT_FRAMES,
    MujocoComposedBinary,
    SceneMeshAlignment,
    ScenePackage,
    load_scene_package,
)


def test_scene_package_roundtrips_mujoco_binaries(tmp_path: Path) -> None:
    package_dir = tmp_path / "store"
    mujoco_scene_path = package_dir / "mujoco" / "hash" / "wrapper.xml"
    mujoco_binary_path = package_dir / "mujoco" / "hash" / "wrapper.mjb"
    composed_path = package_dir / "mujoco" / "composed" / "g1_static.mjb"
    for path in (mujoco_scene_path, mujoco_binary_path, composed_path):
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(b"asset")

    package = ScenePackage(
        package_dir=package_dir,
        source_path=tmp_path / "source.blend",
        alignment=SceneMeshAlignment(),
        mujoco_scene_path=mujoco_scene_path,
        mujoco_binary_path=mujoco_binary_path,
        mujoco_composed_binaries={
            "g1_static": MujocoComposedBinary(
                key="g1_static",
                path=composed_path,
                robot="unitree-g1-groot-wbc",
                entity_policy="static-only",
                spawn={"xy": [9.2, 11.8], "yaw": -1.57},
                metadata={"mujoco_version": "3.3.0"},
            )
        },
    )

    metadata_path = package.write_metadata()
    loaded = load_scene_package(metadata_path)

    assert loaded.mujoco_scene_path == mujoco_scene_path.resolve()
    assert loaded.mujoco_binary_path == mujoco_binary_path.resolve()
    binary = loaded.mujoco_composed_binary(
        key="g1_static",
        robot="unitree-g1-groot-wbc",
        entity_policy="static-only",
    )
    assert binary is not None
    assert binary.path == composed_path.resolve()
    assert binary.spawn == {"xy": [9.2, 11.8], "yaw": -1.57}
    assert binary.metadata == {"mujoco_version": "3.3.0"}
    assert (
        loaded.mujoco_composed_binary_path(
            robot="unitree-g1-groot-wbc",
            entity_policy="static-only",
        )
        == composed_path.resolve()
    )
    assert loaded.mujoco_composed_binary(key="g1_static", robot="other") is None


def _metadata(tmp_path: Path) -> dict[str, Any]:
    return {
        "source_path": str(tmp_path / "source.glb"),
        "package_dir": str(tmp_path),
        "alignment": {
            "scale": 1.0,
            "rotation_zyx_deg": [0.0, 0.0, 0.0],
            "translation": [0.0, 0.0, 0.0],
            "y_up": True,
        },
        "artifact_frames": ARTIFACT_FRAMES,
        "artifacts": {
            "browser_visual": str(tmp_path / "visual.glb"),
            "browser_visuals": {
                "rerun": str(tmp_path / "visual.rerun.glb"),
                "babylon": str(tmp_path / "visual.babylon.glb"),
            },
            "browser_collision": str(tmp_path / "collision.glb"),
            "objects": str(tmp_path / "objects.json"),
            "mujoco_scene": str(tmp_path / "wrapper.xml"),
            "mujoco_binary": str(tmp_path / "wrapper.mjb"),
        },
        "stats": {},
    }


def test_load_scene_package_rejects_missing_artifact_frames(tmp_path: Path) -> None:
    raw = _metadata(tmp_path)
    raw.pop("artifact_frames")
    metadata_path = tmp_path / "scene.meta.json"
    metadata_path.write_text(json.dumps(raw))

    with pytest.raises(ValueError, match="missing artifact frame metadata"):
        load_scene_package(metadata_path)


def test_load_scene_package_rejects_mismatched_artifact_frames(tmp_path: Path) -> None:
    raw = _metadata(tmp_path)
    raw["artifact_frames"] = {
        "browser_visual": "dimos_world",
        "browser_collision": "source",
        "mujoco": "dimos_world",
    }
    metadata_path = tmp_path / "scene.meta.json"
    metadata_path.write_text(json.dumps(raw))

    with pytest.raises(ValueError, match="artifact frame mismatch"):
        load_scene_package(metadata_path)


def test_entity_collision_paths_round_trip(tmp_path: Path) -> None:
    raw = _metadata(tmp_path)
    raw["entities"] = [
        {
            "id": "chair",
            "visual_path": "entities/chair/visual.glb",
            "collision_paths": [
                "entities/chair/mujoco_collision/hull_000.obj",
                "entities/chair/mujoco_collision/hull_001.obj",
            ],
            "descriptor": {"shape_hint": "mesh"},
        }
    ]
    metadata_path = tmp_path / "scene.meta.json"
    metadata_path.write_text(json.dumps(raw))

    package = load_scene_package(metadata_path)

    assert package.entities[0]["collision_paths"] == [
        str(tmp_path / "entities/chair/mujoco_collision/hull_000.obj"),
        str(tmp_path / "entities/chair/mujoco_collision/hull_001.obj"),
    ]
    assert package.to_json_dict()["entities"][0]["collision_paths"] == [
        "entities/chair/mujoco_collision/hull_000.obj",
        "entities/chair/mujoco_collision/hull_001.obj",
    ]


def test_load_scene_package_accepts_expected_artifact_frames(tmp_path: Path) -> None:
    metadata_path = tmp_path / "scene.meta.json"
    metadata_path.write_text(json.dumps(_metadata(tmp_path)))

    package = load_scene_package(metadata_path)

    assert package.visual_path == tmp_path / "visual.glb"
    assert package.browser_visual_path("rerun") == tmp_path / "visual.rerun.glb"
    assert package.browser_visual_path("babylon") == tmp_path / "visual.babylon.glb"
    assert package.browser_collision_path == tmp_path / "collision.glb"
    assert package.objects_path == tmp_path / "objects.json"
    assert package.mujoco_scene_path == tmp_path / "wrapper.xml"
    assert package.mujoco_binary_path == tmp_path / "wrapper.mjb"


def test_scene_package_metadata_uses_package_relative_paths(tmp_path: Path) -> None:
    package = ScenePackage(
        package_dir=tmp_path,
        source_path=tmp_path / "source.glb",
        alignment=SceneMeshAlignment(),
        visual_path=tmp_path / "browser" / "visual.glb",
        browser_visuals={
            "rerun": tmp_path / "browser" / "visual.rerun.glb",
            "babylon": tmp_path / "browser" / "visual.babylon.glb",
        },
        browser_collision_path=tmp_path / "browser" / "collision.glb",
        objects_path=tmp_path / "browser" / "objects.json",
        mujoco_scene_path=tmp_path / "mujoco" / "abc123" / "wrapper.xml",
        mujoco_binary_path=tmp_path / "mujoco" / "abc123" / "wrapper.mjb",
        entities=[
            {
                "id": "chair_001",
                "visual_path": str(tmp_path / "entities" / "chair_001" / "visual.glb"),
            }
        ],
    )

    metadata_path = package.write_metadata()
    raw = json.loads(metadata_path.read_text())

    assert raw["package_dir"] == "."
    assert raw["artifacts"]["browser_visual"] == "browser/visual.glb"
    assert raw["artifacts"]["browser_visuals"] == {
        "babylon": "browser/visual.babylon.glb",
        "rerun": "browser/visual.rerun.glb",
    }
    assert raw["artifacts"]["browser_collision"] == "browser/collision.glb"
    assert raw["artifacts"]["objects"] == "browser/objects.json"
    assert raw["artifacts"]["mujoco_scene"] == "mujoco/abc123/wrapper.xml"
    assert raw["artifacts"]["mujoco_binary"] == "mujoco/abc123/wrapper.mjb"
    assert raw["entities"][0]["visual_path"] == "entities/chair_001/visual.glb"

    loaded = load_scene_package(metadata_path)
    assert loaded.package_dir == tmp_path
    assert loaded.visual_path == tmp_path / "browser" / "visual.glb"
    assert loaded.browser_visual_path("rerun") == tmp_path / "browser" / "visual.rerun.glb"
    assert loaded.browser_visual_path("babylon") == tmp_path / "browser" / "visual.babylon.glb"
    assert loaded.mujoco_scene_path == tmp_path / "mujoco" / "abc123" / "wrapper.xml"
    assert loaded.mujoco_binary_path == tmp_path / "mujoco" / "abc123" / "wrapper.mjb"
    assert loaded.entities[0]["visual_path"] == str(
        tmp_path / "entities" / "chair_001" / "visual.glb"
    )


def test_load_scene_package_tolerates_missing_objects_sidecar(tmp_path: Path) -> None:
    raw = _metadata(tmp_path)
    # Older packages without the semantic sidecar should still load.
    raw["artifacts"].pop("objects")
    metadata_path = tmp_path / "scene.meta.json"
    metadata_path.write_text(json.dumps(raw))

    package = load_scene_package(metadata_path)

    assert package.objects_path is None


def test_load_scene_package_preserves_packaged_entities(tmp_path: Path) -> None:
    raw = _metadata(tmp_path)
    raw["entities"] = [
        {
            "id": "chair_016",
            "descriptor": {"entity_id": "chair_016", "shape_hint": "box"},
        }
    ]
    metadata_path = tmp_path / "scene.meta.json"
    metadata_path.write_text(json.dumps(raw))

    package = load_scene_package(metadata_path)

    assert package.entities[0]["id"] == "chair_016"
