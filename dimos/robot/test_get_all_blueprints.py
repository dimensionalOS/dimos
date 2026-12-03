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

from __future__ import annotations

import sys

import pytest
import typer

from dimos.core.coordination.blueprints import Blueprint, ChoiceAtom, MetaBlueprint, autoconnect
from dimos.core.packages import MODULE_OWNERS
from dimos.robot.all_blueprints import all_blueprints, all_modules
from dimos.robot.get_all_blueprints import (
    MissingPackageError,
    get_by_name,
    get_by_name_or_exit,
    get_module_by_name_or_exit,
)


def test_resolve_string_blueprint():
    bp = get_by_name("demo-mcp-stress-test")
    assert bp is not None


def test_resolve_string_module():
    bp = get_by_name("webcam-module")
    assert bp is not None


def test_resolve_string_blueprint_or_exit():
    bp = get_by_name_or_exit("demo-mcp-stress-test")
    assert bp is not None


def test_resolve_string_module_or_exit():
    bp = get_by_name_or_exit("webcam-module")
    assert bp is not None


@pytest.mark.parametrize("lookup", [get_by_name, get_by_name_or_exit])
def test_exported_composition_stays_unresolved(lookup) -> None:
    blueprint = lookup("demo-capabilities")

    assert isinstance(blueprint, MetaBlueprint)
    assert {atom.module.__name__ for atom in blueprint.solidify().blueprints} == {
        "DemoSensors",
        "DemoRobotActions",
        "DemoMonitoring",
        "McpServer",
        "Agent",
    }


def test_resolve_unknown_name():
    with pytest.raises(ValueError, match="Unknown blueprint or module"):
        get_by_name("nonexistent-blueprint-xyz")


@pytest.mark.parametrize("lookup", [get_by_name, get_by_name_or_exit])
def test_registry_preserves_unresolved_choices(monkeypatch: pytest.MonkeyPatch, lookup) -> None:
    mapping = autoconnect(ChoiceAtom(name="Required", choices={"empty": Blueprint(blueprints=())}))
    monkeypatch.setattr(sys.modules[__name__], "mapping", mapping, raising=False)
    monkeypatch.setitem(all_blueprints, "test-mapping", f"{__name__}:mapping")

    assert lookup("test-mapping") is mapping


@pytest.fixture
def register_import(monkeypatch: pytest.MonkeyPatch, tmp_path):
    """Expose the same dependency through blueprint and module lookup."""
    monkeypatch.syspath_prepend(tmp_path)
    monkeypatch.setitem(MODULE_OWNERS, "dimos.test_sibling", "dimos-test-sibling")
    monkeypatch.setitem(all_blueprints, "test-robot", "registry_test_entry:blueprint")
    monkeypatch.setitem(all_modules, "test-module", "registry_test_entry.TestModule")

    def register(imported: str) -> None:
        (tmp_path / "registry_test_entry.py").write_text(f"import {imported}\n")

    return register


@pytest.mark.parametrize(("name", "kind"), [("test-robot", "blueprint"), ("test-module", "module")])
def test_missing_package_is_named(register_import, name, kind) -> None:
    register_import("dimos.test_sibling")

    with pytest.raises(MissingPackageError) as error:
        get_by_name(name)

    assert (
        str(error.value)
        == f"{kind} {name} needs dimos-test-sibling: pip install dimos-test-sibling"
    )
    assert error.value.name == "dimos.test_sibling"


@pytest.mark.parametrize(
    ("lookup", "name", "kind"),
    [
        (get_by_name_or_exit, "test-robot", "blueprint"),
        (get_by_name_or_exit, "test-module", "module"),
        (get_module_by_name_or_exit, "test-module", "module"),
    ],
)
def test_missing_package_is_printed_on_exit(register_import, capsys, lookup, name, kind) -> None:
    register_import("dimos.test_sibling")

    with pytest.raises(typer.Exit):
        lookup(name)

    assert capsys.readouterr().err.strip() == (
        f"{kind} {name} needs dimos-test-sibling: pip install dimos-test-sibling"
    )


@pytest.mark.parametrize("missing", ["dimos.agents.not_there", "not_installed_here"])
def test_broken_import_keeps_the_module_name(register_import, missing) -> None:
    register_import(missing)

    with pytest.raises(ModuleNotFoundError) as error:
        get_by_name_or_exit("test-robot")

    assert error.value.name == missing
    assert not isinstance(error.value, MissingPackageError)


def test_installed_sibling_without_registry_keeps_import_error(register_import, tmp_path) -> None:
    metadata = tmp_path / "dimos_test_sibling-1.0.dist-info"
    metadata.mkdir()
    (metadata / "METADATA").write_text("Name: dimos-test-sibling\nVersion: 1.0\n")
    register_import("dimos.test_sibling")

    with pytest.raises(ModuleNotFoundError) as error:
        get_by_name("test-module")

    assert error.value.name == "dimos.test_sibling"
    assert not isinstance(error.value, MissingPackageError)
