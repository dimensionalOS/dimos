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
from pathlib import Path
from typing import Any

from fastapi.testclient import TestClient
import jsonschema
import pytest
import yaml

from dimos.core.coordination.blueprints import ChoiceAtom, autoconnect
from dimos.core.module import Module
from dimos.core.stream import In, Out
from dimos.robot.all_blueprints import all_blueprints
from experimental.gateway import annotations as annotation_file, catalog, choices
from experimental.gateway.state import State

GATEWAY = Path(choices.__file__).parent
SCHEMA = json.loads((GATEWAY / "choices.schema.json").read_text())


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


def names(found: dict[str, Any]) -> list[str]:
    return [module["name"] for module in found["modules"]]


@pytest.fixture
def tree() -> dict[str, Any]:
    return choices.describe("robot", ROBOT)


def test_the_tree_is_uniform_a_blueprint_is_an_option_with_no_parent(tree: dict[str, Any]) -> None:
    jsonschema.validate(tree, SCHEMA)
    assert set(tree) == {"name", "modules", "choices"}
    assert names(tree) == ["driver", "keyboard"]
    navigation = tree["choices"][0]
    assert (navigation["id"], navigation["default"]) == ("navigation", "on")
    off, on = navigation["options"]
    assert (off["modules"], off["choices"]) == ([], [])
    assert names(on) == ["planner"]
    odometry = on["choices"][0]
    assert (odometry["id"], odometry["default"]) == ("odometry", "lio")
    assert [names(option) for option in odometry["options"]] == [["lidar", "lio"], ["driver"]]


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
    labelled, errors = catalog.labelled(tree, {}, {"odometry": {"display": "dropdown"}})
    assert not errors
    assert [choice["display"] for choice in choices.every_choice(labelled["choices"])] == [
        "checkbox",
        "dropdown",
    ]


def test_a_choice_without_a_default_must_be_picked() -> None:
    required = choices.describe(
        "arm", autoconnect(ChoiceAtom(name="arm", choices={"real": Driver.blueprint()}))
    )
    with pytest.raises(choices.ChoicesError, match="choice 'arm' is required: pick one of real"):
        choices.active_picks(required)
    assert choices.active_picks(required, required="first") == {"arm": "real"}


def test_picks_resolve_to_the_modules_and_wires_they_run(tree: dict[str, Any]) -> None:
    default = choices.graph(ROBOT, tree)
    assert default["picks"] == {"navigation": "on", "odometry": "lio"}
    assert sorted(names(default)) == ["driver", "keyboard", "lidar", "lio", "planner"]
    lio = next(module for module in default["modules"] if module["name"] == "lio")
    assert {stream["wire"] for stream in lio["streams"]} == {"lidar", "odometry"}
    assert names(choices.graph(ROBOT, tree, {"navigation": "off"})) == ["driver", "keyboard"]
    wheels = choices.graph(ROBOT, tree, {"odometry": "wheels"})
    assert sorted(names(wheels)) == ["driver", "keyboard", "planner"]


def test_the_every_option_graph_tags_what_adds_each_module(tree: dict[str, Any]) -> None:
    everything = choices.super_graph(ROBOT, tree)
    assert everything["all"] and everything["picks"] is None
    tagged = {
        module["name"]: (module["always"], [added["option"] for added in module["added_by"]])
        for module in everything["modules"]
    }
    assert tagged == {
        "driver": (True, ["wheels"]),
        "keyboard": (True, []),
        "planner": (False, ["on"]),
        "lidar": (False, ["lio"]),
        "lio": (False, ["lio"]),
    }


def test_yaml_and_json_load_the_same_and_yaml_writes_repeats_once(tree: dict[str, Any]) -> None:
    written = choices.to_yaml(tree)
    assert yaml.safe_load(written) == json.loads(json.dumps(tree)) == tree
    # the driver: the blueprint runs it, and the wheels option sets it up again
    assert written.count("class: ") == len(
        {module["name"] for module in choices.super_graph(ROBOT, tree)["modules"]}
    )
    assert "&driver" in written and "*driver" in written


def test_annotations_label_choices_and_say_what_names_nothing(tree: dict[str, Any]) -> None:
    notes = {
        "navigation": {
            "label": "Include navigate-to-location",
            "display": "buttons",
            "options": {"on": {"label": "On"}, "maybe": {"label": "?"}},
        },
        "gps": {"label": "GPS"},
    }
    labelled, errors = catalog.labelled(tree, {}, notes)
    navigation = labelled["choices"][0]
    assert (navigation["label"], navigation["display"]) == (
        "Include navigate-to-location",
        "buttons",
    )
    assert [option["label"] for option in navigation["options"]] == ["off", "On"]
    assert errors == [
        "robot: annotations.yaml describes choice 'gps', which it doesn't have",
        "robot: annotations.yaml describes option 'maybe' of choice 'navigation', which has only off, on",
    ]
    # the tree it was given is left as it was
    assert tree["choices"][0]["label"] == "navigation"


def test_malformed_choice_annotations_are_explained() -> None:
    errors = annotation_file.choice_note_errors(
        "robot",
        {
            "navigation": {"display": "slider", "options": {True: {"label": "On"}}},
            "odometry": {"labels": "x"},
        },
    )
    assert errors == [
        "robot: choice 'navigation' has display 'slider', not one of checkbox, buttons, dropdown",
        "robot: choice 'navigation' option True isn't a string: quote it ('on', 'off')",
        "robot: choice 'odometry' has unknown key 'labels'",
    ]


def test_annotations_yaml_choices_are_well_formed() -> None:
    source = annotation_file.load()
    for robot in source["robots"].values():
        for name, blueprint in robot["blueprints"].items():
            assert not annotation_file.choice_note_errors(name, blueprint.get("choices") or {})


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
            for module in choices.super_graph(ROBOT, tree)["modules"]
        },
    }
    notes = {
        "robots": {"r": {"blueprints": {"robot": {"choices": {"gps": {}}}}}},
        "abilities": {"navigation": {}},
        "module_abilities": {"Planner": ["navigation"]},
    }
    entry = catalog.blueprints([{"name": "robot"}], cache, notes)[0]
    on = entry["choices"][0]["options"][1]
    assert on["abilities"] == ["navigation"]
    # a module only a non-default option runs still lists the blueprint
    assert {module["name"]: module["blueprints"] for module in catalog.modules(cache)}["Lidar"] == [
        "robot"
    ]
    assert catalog.errors(cache, notes) == [
        "robot: annotations.yaml describes choice 'gps', which it doesn't have"
    ]


def test_the_go2_example_matches_its_labelled_tree_and_files() -> None:
    found = choices.labelled_tree("go2-dds-choices")
    jsonschema.validate(found, SCHEMA)
    navigation = found["choices"][0]
    assert (navigation["label"], navigation["display"], navigation["default"]) == (
        "Include navigate-to-location",
        "checkbox",
        "on",
    )
    assert [choice["id"] for choice in choices.every_choice(found["choices"])] == [
        "navigation",
        "odometry",
    ]
    regenerate = "python -m experimental.gateway.choices go2-dds-choices experimental/gateway/choice_atoms_example.json (and .yaml)"
    assert json.loads((GATEWAY / "choice_atoms_example.json").read_text()) == found, regenerate
    assert (GATEWAY / "choice_atoms_example.yaml").read_text() == choices.to_yaml(found), regenerate


def fake_introspection(state: State, monkeypatch: pytest.MonkeyPatch, asked: list[Any]) -> None:
    tree = choices.describe("go2-dds-choices", ROBOT)

    async def introspected(args: list[str], stdin: Any = None, source: Any = None) -> Any:
        asked.append((args, stdin))
        if args[0] == "choices":
            return tree
        try:
            if stdin["all"]:
                return choices.super_graph(ROBOT, tree)
            return choices.graph(ROBOT, tree, stdin["picks"])
        except choices.ChoicesError as error:
            return {"refused": str(error)}

    state.listed = [{"name": "go2-dds-choices", "kind": "builtin"}]
    monkeypatch.setattr(state, "introspected", introspected)


def test_the_choices_endpoint_serves_the_labelled_tree_as_json_or_yaml(
    client: TestClient, state: State, monkeypatch: pytest.MonkeyPatch
) -> None:
    fake_introspection(state, monkeypatch, [])
    found = client.get("/catalog/blueprints/go2-dds-choices/choices")
    assert found.status_code == 200, found.text
    assert found.json()["choices"][0]["label"] == "Include navigate-to-location"
    written = client.get("/catalog/blueprints/go2-dds-choices/choices?format=yaml")
    assert written.headers["content-type"].startswith("application/yaml")
    assert yaml.safe_load(written.text) == found.json()
    assert client.get("/catalog/blueprints/go2-dds-choices/choices?format=xml").status_code == 400


def test_the_graph_endpoint_resolves_picks_or_shows_every_option(
    client: TestClient, state: State, monkeypatch: pytest.MonkeyPatch
) -> None:
    asked: list[Any] = []
    fake_introspection(state, monkeypatch, asked)
    url = "/catalog/blueprints/go2-dds-choices/graph"
    default = client.get(url).json()
    assert default["picks"] == {"navigation": "on", "odometry": "lio"}
    off = client.get(f"{url}?choice=navigation=off")
    assert off.status_code == 200, off.text
    assert names(off.json()) == ["driver", "keyboard"]
    assert asked[-1] == (
        ["graph", "go2-dds-choices"],
        {"picks": {"navigation": "off"}, "all": False},
    )
    everything = client.get(f"{url}?all=true").json()
    assert {module["name"] for module in everything["modules"]} >= {"lidar", "lio", "planner"}
    refused = client.get(f"{url}?choice=navigation=off&choice=odometry=wheels")
    assert (refused.status_code, refused.json()["error"]) == (
        400,
        "no active choice named odometry",
    )
    assert client.get(f"{url}?choice=navigation").status_code == 400
    assert client.get(f"{url}?all=true&choice=navigation=off").status_code == 400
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
    jsonschema.validate(tree, SCHEMA)
    assert yaml.safe_load(choices.to_yaml(tree)) == json.loads(json.dumps(tree)) == tree
    # modules picked by environment variables (unitree-go2-multi without ROBOT_IPS) may resolve to none
    resolved = choices.resolve(blueprint, choices.active_picks(tree, required="first"))
    assert isinstance(resolved["modules"], list)
