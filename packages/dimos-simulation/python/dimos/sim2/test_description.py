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

import pytest

from dimos.core.module_events import ModuleEvent
from dimos.robot.assets.model import UsdModel
from dimos.sim2.description import (
    SceneConfig,
    compose_scene,
    materialize_scene,
    scene_gravity,
    scene_revision,
    when_scene_modules_started,
)
from dimos.utils.usd_utils.pxr import load_pxr


@pytest.fixture
def scene():
    pytest.importorskip("pxr")
    return UsdModel.from_layer('#usda 1.0\n(defaultPrim = "world")\ndef Xform "world" {}\n')


def test_scene_selection_survives_config_serialization(scene):
    restored = SceneConfig.model_validate(SceneConfig(scene=scene).model_dump())
    assert restored.scene.usd == scene.usd
    assert scene_revision(restored.scene) == scene_revision(scene)


def test_scene_defaults_to_hardware_composition():
    assert SceneConfig().scene is None


def test_composition_requires_a_root_hardware_module():
    with pytest.raises(ValueError, match="exactly one unmounted"):
        compose_scene([])


def test_scene_identity_does_not_depend_on_a_consumers_cache_directory(tmp_path):
    pytest.importorskip("pxr")
    scenes = []
    for host in ("physics", "renderer"):
        cache = tmp_path / host
        cache.mkdir()
        mesh = cache / "mesh.usda"
        mesh.write_text('#usda 1.0\n(defaultPrim = "shape")\ndef Cube "shape" {}\n')
        scenes.append(
            UsdModel.from_layer(f"""#usda 1.0
(defaultPrim = "world")
def Xform "world" {{
    def Xform "object" (prepend references = @{mesh}@) {{}}
}}
""")
        )
    assert scenes[0].usd != scenes[1].usd
    assert scene_revision(scenes[0]) == scene_revision(scenes[1])
    changed = UsdModel.from_layer(scenes[1].usd.replace('"object"', '"another_object"'))
    assert scene_revision(changed) != scene_revision(scenes[0])


def test_compose_once_after_all_deployed_providers_have_started(mocker):
    module = mocker.Mock()
    module.config.deployed_modules = ("one", "two")
    module.module_client.side_effect = lambda event: event.name
    compose = mocker.Mock()
    when_scene_modules_started(module, compose, mocker.Mock())
    receive = module.watch_modules.call_args.args[0]
    for name, event in [
        ("other", "module_started"),
        ("two", "module_started"),
        ("two", "module_stopped"),
        ("one", "module_started"),
    ]:
        receive(ModuleEvent(event=event, name=name, rpc_name=name, timestamp=0))
    compose.assert_not_called()
    for name in ("two", "two", "one"):
        receive(ModuleEvent(event="module_started", name=name, rpc_name=name, timestamp=0))
    compose.assert_called_once_with(["one", "two"])


def test_compose_runs_at_once_without_deployed_providers(mocker):
    module = mocker.Mock()
    module.config.deployed_modules = ()
    compose, fail = mocker.Mock(), mocker.Mock()
    when_scene_modules_started(module, compose, fail)
    compose.assert_called_once_with([])
    fail.assert_not_called()


def test_a_provider_crash_fails_the_scene_instead_of_waiting(mocker):
    module = mocker.Mock()
    module.config.deployed_modules = ("one", "two")
    compose, fail = mocker.Mock(), mocker.Mock()
    when_scene_modules_started(module, compose, fail)
    receive = module.watch_modules.call_args.args[0]
    receive(ModuleEvent(event="module_started", name="one", rpc_name="one", timestamp=0))
    receive(
        ModuleEvent(event="module_crashed", name="two", rpc_name="two", timestamp=0, error="boom")
    )
    receive(ModuleEvent(event="module_started", name="two", rpc_name="two", timestamp=0))
    compose.assert_not_called()
    fail.assert_called_once()
    assert "two" in str(fail.call_args.args[0])


def _room(directory, part: str) -> UsdModel:
    directory.mkdir(parents=True)
    (directory / "part.usda").write_text(
        f'#usda 1.0\n(defaultPrim = "{part}")\ndef Cube "{part}" {{}}\n'
    )
    room = directory / "room.usda"
    room.write_text(
        '#usda 1.0\n(defaultPrim = "world")\ndef Xform "world" {\n'
        '    def "object" (prepend references = @part.usda@) {}\n}\n'
    )
    return UsdModel.from_file(room)


def test_scene_revision_changes_when_a_file_it_references_changes(tmp_path):
    pytest.importorskip("pxr")
    first, second = _room(tmp_path / "first", "box"), _room(tmp_path / "second", "crate")
    assert first.usd == second.usd
    assert scene_revision(first) != scene_revision(second)
    assert scene_revision(first) == scene_revision(_room(tmp_path / "again", "box"))


def _two_parts(directory, first: str, second: str) -> UsdModel:
    directory.mkdir(parents=True)
    for name, part in (("left.usda", first), ("right.usda", second)):
        (directory / name).write_text(
            f'#usda 1.0\n(defaultPrim = "{part}")\ndef Cube "{part}" {{}}\n'
        )
    room = directory / "room.usda"
    room.write_text(
        '#usda 1.0\n(defaultPrim = "world")\ndef Xform "world" {\n'
        '    def "left" (prepend references = @left.usda@) {}\n'
        '    def "right" (prepend references = @right.usda@) {}\n}\n'
    )
    return UsdModel.from_file(room)


def test_scene_revision_changes_when_two_files_swap_contents(tmp_path):
    pytest.importorskip("pxr")
    before = _two_parts(tmp_path / "before", "box", "crate")
    swapped = _two_parts(tmp_path / "swapped", "crate", "box")
    assert scene_revision(before) != scene_revision(swapped)


def test_a_scene_from_a_relative_path_resolves_its_files_beside_it(tmp_path, monkeypatch):
    pytest.importorskip("pxr")
    _room(tmp_path / "fixtures", "box")
    monkeypatch.chdir(tmp_path)
    cached = materialize_scene(UsdModel.from_file("fixtures/room.usda"))
    pxr = load_pxr()
    stage = pxr.Usd.Stage.Open(str(cached.source_path))
    assert stage.GetPrimAtPath("/world/object").GetTypeName() == "Cube"


@pytest.mark.parametrize(
    "physics_scene, gravity",
    [
        ("", (0.0, 0.0, -9.81)),
        ('def PhysicsScene "physics" {}', (0.0, 0.0, -9.81)),
        (
            'def PhysicsScene "physics" {\n'
            "    vector3f physics:gravityDirection = (1, 0, 0)\n"
            "    float physics:gravityMagnitude = 1.62\n}",
            (1.62, 0.0, 0.0),
        ),
    ],
)
def test_gravity_comes_from_the_scenes_physics_scene_prim(physics_scene, gravity):
    pytest.importorskip("pxr")
    usd = f'#usda 1.0\n(defaultPrim = "world")\ndef Xform "world" {{}}\n{physics_scene}\n'
    assert scene_gravity(UsdModel.from_layer(usd)) == pytest.approx(gravity)
