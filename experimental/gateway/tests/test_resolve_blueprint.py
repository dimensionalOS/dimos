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

"""dimos-react's resolveBlueprint, run on a blueprint's composition, gives what solidify() and /graph give."""

from __future__ import annotations

import json
import os
from pathlib import Path
import shutil
import subprocess
from typing import Any

import pytest

from dimos.core.coordination.blueprints import ChoiceAtom, autoconnect
from dimos.core.module import Module, ModuleConfig
from dimos.core.stream import In, Out
from dimos.core.transport import LCMTransport
from dimos.robot.all_blueprints import all_blueprints
from experimental.gateway import choices
from experimental.gateway.composition import composition, to_yaml

# the dimos-react release whose resolver this checks; DIMOS_REACT_DIR=<a checkout> checks that one instead
DIMOS_REACT_TAG = "v0.3.23"
# the yaml package range Desktop's app declares (dimos-react has no YAML reader); DIMOS_YAML_VERSION=<version> checks another
YAML_VERSION = os.environ.get("DIMOS_YAML_VERSION", "^2.9.1")

RUNNER = """
import { parse } from "npm:yaml@YAML_VERSION"
import { resolveBlueprint } from "RESOLVER"
const cases = JSON.parse(await new Response(Deno.stdin.readable).text())
console.log(JSON.stringify(cases.map((each) => {
    try {
        const { modules } = resolveBlueprint(parse(each.composition_yaml, { maxAliasCount: -1 }), each.picks)
        return modules.map(({ name, module, streams, ...rest }) => ({ name, class: rest.class, module, streams }))
    } catch (error) {
        return { refused: String(error?.message ?? error) }
    }
})))
"""


def dimos_react(path: str) -> str:
    local = os.environ.get("DIMOS_REACT_DIR")
    if local:
        return Path(local, path).resolve().as_uri()
    return f"https://raw.githubusercontent.com/dimensionalOS/dimos-react/{DIMOS_REACT_TAG}/{path}"


def resolved_in_typescript(cases: list[dict[str, Any]], tmp_path: Path) -> list[Any]:
    deno = shutil.which("deno")
    if deno is None:
        pytest.skip("deno runs dimos-react's resolver; it isn't installed")
    script = tmp_path / "resolve.ts"
    script.write_text(
        RUNNER.replace("YAML_VERSION", YAML_VERSION).replace(
            "RESOLVER", dimos_react("src/graph/resolve.ts")
        )
    )
    done = subprocess.run(
        [
            deno,
            "run",
            "--no-config",
            "--allow-read",
            "--allow-net",
            "--allow-env",
            str(script),
        ],
        input=json.dumps(cases),
        capture_output=True,
        text=True,
        check=True,
    )
    answer: list[Any] = json.loads(done.stdout)
    return answer


def every_pick_set(tree: dict[str, Any]) -> list[dict[str, str]]:
    """As many distinct pick sets as the blueprint has options: the defaults first, then one option changed at a time from those found."""
    most = sum(len(choice["options"]) for choice in choices.every_choice(tree["choices"]))
    required = {
        choice["id"]: choice["options"][0]["value"]
        for choice in choices.every_choice(tree["choices"])
        if choice["default"] is None
    }

    def active(picks: dict[str, str]) -> dict[str, str] | None:
        # a pick under an option no longer picked is dropped, not refused
        reached: dict[str, str] = {}

        def walk(level: list[dict[str, Any]]) -> None:
            for choice in level:
                value = picks.get(choice["id"], choice["default"])
                option = next((each for each in choice["options"] if each["value"] == value), None)
                if value is not None and option is not None:
                    reached[choice["id"]] = value
                    walk(option["choices"])

        walk(tree["choices"])
        try:
            return choices.active_picks(tree, reached)
        except choices.ChoicesError:
            return None

    start = active(required)
    found = [] if start is None else [start]
    for base in found:
        for choice in choices.every_choice(tree["choices"]):
            if choice["id"] not in base:
                continue
            for option in choice["options"]:
                picks = active({**base, choice["id"]: option["value"]})
                if picks is not None and picks not in found and len(found) < most:
                    found.append(picks)
    return found


def cases(blueprint: Any, name: str) -> tuple[list[dict[str, Any]], list[Any]]:
    """Each pick set's composition and picks, and what Python resolves it to (or that it refuses)."""
    tree = choices.describe(name, blueprint)
    # as the endpoint serves it: YAML, a repeated part written once
    composed = to_yaml(json.loads(json.dumps(composition(blueprint))))
    asked, expected = [], []
    for picks in every_pick_set(tree):
        asked.append({"blueprint": name, "composition_yaml": composed, "picks": picks})
        try:
            expected.append(json.loads(json.dumps(choices.resolve(blueprint, picks)["modules"])))
        except ValueError as error:
            expected.append({"refused": str(error)})
    return asked, expected


def same(found: list[Any], expected: list[Any]) -> None:
    for got, want in zip(found, expected, strict=True):
        if isinstance(want, dict):
            assert isinstance(got, dict), f"python refused ({want['refused']}), the resolver didn't"
        else:
            assert got == want


class Camera(Module):
    config: ModuleConfig
    image: Out[int]
    tf: Out[str]


class Viewer(Module):
    image: In[int]
    tf: In[str]


class Planner(Module):
    goal: In[int]
    path: Out[int]


class Recorder(Module):
    path: In[int]
    image: In[int]


# namespaces (shared and not), a class remapping deferred until choices resolve, a pinned topic, a disabled module, a nested choice
WIRING = autoconnect(
    Viewer.blueprint(),
    ChoiceAtom(
        name="cameras",
        default="two",
        choices={
            "one": Camera.blueprint(),
            "two": autoconnect(
                Camera.blueprint().namespace("front", shared={"image"}),
                Camera.blueprint().namespace("rear"),
            ),
        },
    ),
    ChoiceAtom(
        name="planning",
        default="on",
        choices={
            "off": autoconnect(),
            "on": autoconnect(
                Planner.blueprint(),
                ChoiceAtom(
                    name="recorder",
                    default="off",
                    choices={"off": autoconnect(), "on": Recorder.blueprint()},
                ),
            )
            .remappings([(Planner, "path", "plan")])
            .transports({("plan", int): LCMTransport.spec("/planner/plan")}),
        },
    ),
).disabled_modules(Recorder)


def test_the_resolver_wires_namespaces_remappings_pinned_topics_and_choices_as_python_does(
    tmp_path: Path,
) -> None:
    asked, expected = cases(WIRING, "wiring")
    assert len(asked) == 6
    same(resolved_in_typescript(asked, tmp_path), expected)


@pytest.mark.self_hosted
def test_the_resolver_matches_every_registered_blueprint(tmp_path: Path) -> None:
    from dimos.robot.get_all_blueprints import get_by_name

    asked: list[dict[str, Any]] = []
    expected: list[Any] = []
    for name in sorted(all_blueprints):
        try:
            blueprint = get_by_name(name)
        except ImportError:
            continue
        more_asked, more_expected = cases(blueprint, name)
        asked += more_asked
        expected += more_expected
    found = resolved_in_typescript(asked, tmp_path)
    wrong = [
        f"{each['blueprint']} {each['picks']}"
        for each, got, want in zip(asked, found, expected, strict=True)
        if got != want and not (isinstance(got, dict) and isinstance(want, dict))
    ]
    assert not wrong, f"{len(wrong)} of {len(asked)} differ: {wrong[:10]}"
