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

import json
from typing import Any

from fastapi.testclient import TestClient
import pytest
import yaml

from dimos.core.coordination.blueprints import ChoiceAtom, autoconnect
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.robot.all_blueprints import all_blueprints
from experimental.gateway import annotations as annotation_file, catalog, choices
from experimental.gateway.state import State


class Driver(Module):
    odometry: Out[int]
    cmd_vel: In[int]


class Keyboard(Module):
    cmd_vel: Out[int]


class Planner(Module):
    odometry: In[int]
    cmd_vel: Out[int]


class Lidar(Module):
    lidar: Out[int]


class Lio(Module):
    lidar: In[int]
    odometry: Out[int]


# drive always; navigation on top (default on), on the odometry a nested choice picks
ROBOT = autoconnect(
    Driver.blueprint(),
    Keyboard.blueprint(),
    ChoiceAtom(
        name="navigation",
        default="on",
        choices={
            "off": autoconnect(),
            "on": autoconnect(
                Planner.blueprint(),
                ChoiceAtom(
                    name="odometry",
                    default="lio",
                    choices={
                        "lio": autoconnect(Lidar.blueprint(), Lio.blueprint()),
                        "wheels": Driver.blueprint(),
                    },
                ),
            ),
        },
    ),
)


class CameraConfig(ModuleConfig):
    mode: str = "photo"
    api_key: str = ""


class Camera(Module):
    config: CameraConfig
    image: Out[int]


# each option's own config: a real camera's (inner .global_config() first, the option's own after) or the sim's
CAMERA_ROBOT = autoconnect(
    Driver.blueprint(),
    ChoiceAtom(
        name="camera",
        default="real",
        choices={
            "real": autoconnect(
                Camera.blueprint(mode="video", api_key="s3cret").global_config(n_workers=9)
            ).global_config(n_workers=3, robot_ip="10.0.0.2"),
            "sim": Camera.blueprint().global_config(simulation=True),
        },
    ),
).global_config(n_workers=2)


def names(found: dict[str, Any]) -> list[str]:
    return [module["name"] for module in found["modules"]]


@pytest.fixture
def tree() -> dict[str, Any]:
    return choices.describe("robot", ROBOT)


def test_the_tree_is_uniform_a_blueprint_is_an_option_with_no_parent(tree: dict[str, Any]) -> None:
    assert set(tree) == {"name", "modules", "global_config", "choices"}
    assert names(tree) == ["driver", "keyboard"]
    navigation = tree["choices"][0]
    assert (navigation["id"], navigation["default"]) == ("navigation", "on")
    off, on = navigation["options"]
    assert (off["modules"], off["choices"]) == ([], [])
    assert names(on) == ["planner"]
    odometry = on["choices"][0]
    assert (odometry["id"], odometry["default"]) == ("odometry", "lio")
    assert [names(option) for option in odometry["options"]] == [["lidar", "lio"], ["driver"]]


def test_each_option_says_its_modules_streams_config_and_global_config() -> None:
    tree = choices.describe("camera-robot", CAMERA_ROBOT)
    assert tree["global_config"] == {"n_workers": 2}
    assert tree["modules"][0]["streams"] == [
        {"name": "odometry", "type": "int", "direction": "out"},
        {"name": "cmd_vel", "type": "int", "direction": "in"},
    ]
    real, sim = tree["choices"][0]["options"]
    assert real["global_config"] == {"n_workers": 3, "robot_ip": "10.0.0.2"}
    assert sim["global_config"] == {"simulation": True}
    camera = real["modules"][0]
    assert camera["streams"] == [{"name": "image", "type": "int", "direction": "out"}]
    # a secret never leaves the robot
    assert camera["config"] == {"mode": "video", "api_key": "•••"}
    assert sim["modules"][0]["config"] == {}
    assert json.loads(json.dumps(tree)) == tree


def test_each_choice_keeps_its_own_default_and_nested_ones_apply_only_when_picked(
    tree: dict[str, Any],
) -> None:
    assert choices.active_picks(tree) == {"navigation": "on", "odometry": "lio"}
    assert choices.active_picks(tree, {"navigation": "off"}) == {"navigation": "off"}
    assert choices.active_picks(tree, {"odometry": "wheels"}) == {
        "navigation": "on",
        "odometry": "wheels",
    }
    with pytest.raises(choices.ChoicesError, match="no active choice named odometry"):
        choices.active_picks(tree, {"navigation": "off", "odometry": "wheels"})
    with pytest.raises(choices.ChoicesError, match="choice 'odometry' has no option 'gps'"):
        choices.active_picks(tree, {"odometry": "gps"})


@pytest.mark.parametrize(
    ("values", "display"),
    [
        (["off", "on"], "checkbox"),
        (["True", "False"], "checkbox"),
        (["on", "auto"], "buttons"),
        (["real"], "buttons"),
        (["a", "b", "c", "d"], "buttons"),
        (["a", "b", "c", "d", "e"], "dropdown"),
    ],
)
def test_a_choice_shows_as_its_options_suggest(values: list[str], display: str) -> None:
    assert choices.display_for(values) == display


def test_the_tree_says_each_choices_display_and_annotations_override_it(
    tree: dict[str, Any],
) -> None:
    navigation, odometry = choices.every_choice(tree["choices"])
    assert (navigation["display"], odometry["display"]) == ("checkbox", "buttons")
    choices.annotate(tree, {"odometry": {"display": "dropdown"}})
    assert [choice["display"] for choice in choices.every_choice(tree["choices"])] == [
        "checkbox",
        "dropdown",
    ]


def test_a_choice_without_a_default_must_be_picked() -> None:
    required = choices.describe(
        "arm", autoconnect(ChoiceAtom(name="arm", choices={"real": Driver.blueprint()}))
    )
    with pytest.raises(choices.ChoicesError, match="choice 'arm' is required: pick one of real"):
        choices.active_picks(required)
    assert choices.active_picks(required, {"arm": "real"}) == {"arm": "real"}


def test_picks_resolve_to_the_modules_and_wires_they_run(tree: dict[str, Any]) -> None:
    default = choices.graph(ROBOT, tree)
    assert default["picks"] == {"navigation": "on", "odometry": "lio"}
    assert sorted(names(default)) == ["driver", "keyboard", "lidar", "lio", "planner"]
    lio = next(module for module in default["modules"] if module["name"] == "lio")
    assert {stream["wire"] for stream in lio["streams"]} == {"lidar", "odometry"}
    assert names(choices.graph(ROBOT, tree, {"navigation": "off"})) == ["driver", "keyboard"]
    wheels = choices.graph(ROBOT, tree, {"odometry": "wheels"})
    assert sorted(names(wheels)) == ["driver", "keyboard", "planner"]


def test_annotations_label_choices_and_ignore_what_names_nothing(tree: dict[str, Any]) -> None:
    notes = {
        "navigation": {
            "label": "Include navigate-to-location",
            "display": "buttons",
            "options": {"on": {"label": "On"}, "maybe": {"label": "?"}},
        },
        "gps": {"label": "GPS"},
    }
    choices.annotate(tree, notes)
    navigation = tree["choices"][0]
    assert (navigation["label"], navigation["display"]) == (
        "Include navigate-to-location",
        "buttons",
    )
    assert [option["label"] for option in navigation["options"]] == ["off", "On"]


def test_the_catalog_lists_choices_and_every_options_modules(tree: dict[str, Any]) -> None:
    record = {
        "name": "robot",
        "importable": True,
        "modules": tree["modules"],
        "choices": tree["choices"],
    }
    cache = {
        "results": {"robot": record},
        "modules": {
            module["class"]: {"name": module["module"], "class": module["class"], "rpcs": []}
            for picks in ({}, {"odometry": "wheels"})
            for module in choices.graph(ROBOT, tree, picks)["modules"]
        },
    }
    notes = {
        "robots": {"r": {"blueprints": {"robot": {"choices": {"navigation": {"label": "Nav"}}}}}},
    }
    entry = catalog.blueprints([{"name": "robot"}], cache, notes)[0]
    assert entry["choices"][0]["label"] == "Nav"
    # a module only a non-default option runs still lists the blueprint
    assert {module["name"]: module["blueprints"] for module in catalog.modules(cache)}["Lidar"] == [
        "robot"
    ]


def fake_introspection(state: State, monkeypatch: pytest.MonkeyPatch, asked: list[Any]) -> None:
    tree = choices.describe("robot", ROBOT)

    async def introspected(args: list[str], stdin: Any = None, source: Any = None) -> Any:
        asked.append((args, stdin))
        try:
            return choices.graph(ROBOT, tree, stdin["picks"])
        except choices.ChoicesError as error:
            return {"refused": str(error)}

    state.listed = [{"name": "robot", "kind": "builtin"}]
    monkeypatch.setattr(state, "introspected", introspected)


def test_the_graph_endpoint_resolves_picks(
    client: TestClient, state: State, monkeypatch: pytest.MonkeyPatch
) -> None:
    asked: list[Any] = []
    fake_introspection(state, monkeypatch, asked)
    url = "/catalog/blueprints/robot/graph"
    default = client.get(url).json()
    assert default["picks"] == {"navigation": "on", "odometry": "lio"}
    off = client.get(f"{url}?choice=navigation=off")
    assert off.status_code == 200, off.text
    assert names(off.json()) == ["driver", "keyboard"]
    assert asked[-1] == (
        ["graph", "robot"],
        {"picks": {"navigation": "off"}},
    )
    refused = client.get(f"{url}?choice=navigation=off&choice=odometry=wheels")
    assert (refused.status_code, refused.json()["error"]) == (
        400,
        "no active choice named odometry",
    )
    assert client.get(f"{url}?choice=navigation").status_code == 400
    assert client.get("/catalog/blueprints/nope/graph").status_code == 404


@pytest.mark.self_hosted
@pytest.mark.parametrize("name", sorted(all_blueprints))
def test_every_registered_blueprint_serializes_and_resolves(name: str) -> None:
    from dimos.robot.get_all_blueprints import get_by_name

    blueprint = None
    try:
        blueprint = get_by_name(name)
    except ImportError:
        pass
    if blueprint is None:
        pytest.skip("an optional dependency is missing; the catalog reports it as an import error")
    tree = choices.describe(name, blueprint)
    assert json.loads(json.dumps(tree)) == tree
    # modules picked by environment variables (unitree-go2-multi without ROBOT_IPS) may resolve to none
    first = {
        choice["id"]: choice["options"][0]["value"]
        for choice in choices.every_choice(tree["choices"])
        if choice["default"] is None
    }
    resolved = choices.resolve(blueprint, choices.active_picks(tree, first))
    assert isinstance(resolved["modules"], list)


def test_choice_notes_go_under_each_blueprint_written_once_and_keep_hand_labels(
    tree: dict[str, Any],
) -> None:
    text = "robots:\n  r:\n    blueprints:\n        a:\n          title: A\n        b:\n          title: B\n        c:\n          title: C\n"
    note = choices.note_for(tree, {"navigation": {"label": "Nav"}})
    assert note["navigation"]["label"] == "Nav"
    assert note["odometry"]["options"]["wheels"] == {"label": "wheels"}
    written = choices.with_choice_notes(text, {"a": note, "b": note})
    assert written.count("&choices_navigation_odometry") == 1
    assert written.count("*choices_navigation_odometry") == 1
    loaded = yaml.safe_load(written)["robots"]["r"]["blueprints"]
    assert loaded["a"]["choices"] == loaded["b"]["choices"] == note
    assert loaded["c"] == {"title": "C"}
    # writing again changes nothing
    assert choices.with_choice_notes(written, {"a": note, "b": note}) == written


@pytest.mark.self_hosted
def test_annotations_yaml_has_every_blueprints_choices() -> None:
    path = annotation_file.SOURCE_FILE
    before = path.read_text()
    try:
        assert choices.write_choice_notes() == []
        assert path.read_text() == before, "run python -m experimental.gateway.choices"
    finally:
        path.write_text(before)
