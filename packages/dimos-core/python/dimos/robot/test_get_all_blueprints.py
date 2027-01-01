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
import sys

import pytest
import typer

from dimos import DIMOS_PROJECT_ROOT
from dimos.core import packages
from dimos.core.coordination.blueprints import Blueprint, ChoiceAtom, autoconnect
from dimos.core.packages import MissingPackageError
from dimos.robot.all_blueprints import all_blueprints, all_modules, optional_imports
from dimos.robot.get_all_blueprints import (
    get_by_name,
    get_by_name_or_exit,
    get_module_by_name_or_exit,
)


def test_resolve_string_blueprint():
    bp = get_by_name("replay")
    assert bp is not None


def test_resolve_string_module():
    bp = get_by_name("memory-module")
    assert bp is not None


def test_resolve_string_blueprint_or_exit():
    bp = get_by_name_or_exit("replay")
    assert bp is not None


def test_resolve_string_module_or_exit():
    bp = get_by_name_or_exit("memory-module")
    assert bp is not None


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
    monkeypatch.setitem(optional_imports, "dimos.test_sibling.planner", "dimos-test-sibling")
    monkeypatch.setattr(packages, "IS_CHECKOUT", False)
    version = packages.installed_version
    monkeypatch.setattr(
        packages,
        "installed_version",
        lambda name: "1.2.3" if name == "dimos-core" else version(name),
    )
    monkeypatch.setitem(all_blueprints, "test-robot", "registry_test_entry:blueprint")
    monkeypatch.setitem(all_modules, "test-module", "registry_test_entry.TestModule")

    def register(imported: str) -> None:
        (tmp_path / "registry_test_entry.py").write_text(f"import {imported}\n")

    return register


@pytest.mark.parametrize(("name", "kind"), [("test-robot", "blueprint"), ("test-module", "module")])
def test_missing_package_is_named(register_import, name, kind) -> None:
    register_import("dimos.test_sibling.planner")

    with pytest.raises(MissingPackageError) as error:
        get_by_name(name)

    assert (
        str(error.value)
        == f"{kind} {name} needs dimos-test-sibling: pip install dimos-test-sibling==1.2.3"
    )
    assert error.value.name == "dimos.test_sibling"


def test_a_checkout_names_the_sync_of_the_missing_package(
    register_import, monkeypatch: pytest.MonkeyPatch
) -> None:
    register_import("dimos.test_sibling.planner")
    monkeypatch.setattr(packages, "IS_CHECKOUT", True)

    with pytest.raises(
        MissingPackageError,
        match="needs dimos-test-sibling: uv sync --package dimos-test-sibling --inexact",
    ):
        get_by_name("test-robot")


def test_outside_the_checkout_the_sync_names_it(
    monkeypatch: pytest.MonkeyPatch, tmp_path: Path
) -> None:
    monkeypatch.setattr(packages, "IS_CHECKOUT", True)
    monkeypatch.chdir(tmp_path)

    assert packages.install_command("dimos-mapping") == (
        f"uv sync --project {DIMOS_PROJECT_ROOT} --package dimos-mapping --inexact"
    )


@pytest.mark.parametrize(
    ("lookup", "name", "kind"),
    [
        (get_by_name_or_exit, "test-robot", "blueprint"),
        (get_by_name_or_exit, "test-module", "module"),
        (get_module_by_name_or_exit, "test-module", "module"),
    ],
)
def test_missing_package_is_printed_on_exit(register_import, capsys, lookup, name, kind) -> None:
    register_import("dimos.test_sibling.planner")

    with pytest.raises(typer.Exit):
        lookup(name)

    assert capsys.readouterr().err.strip() == (
        f"{kind} {name} needs dimos-test-sibling: pip install dimos-test-sibling==1.2.3"
    )


@pytest.mark.parametrize("missing", ["dimos.core.not_there", "not_installed_here"])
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
    register_import("dimos.test_sibling.planner")

    with pytest.raises(ModuleNotFoundError) as error:
        get_by_name("test-module")

    assert error.value.name == "dimos.test_sibling"
    assert not isinstance(error.value, MissingPackageError)
