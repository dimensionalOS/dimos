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

import difflib
import re
from typing import NoReturn

import typer

from dimos.core.coordination.blueprints import Blueprint, MetaBlueprint
from dimos.core.packages import owner
from dimos.robot.all_blueprints import all_blueprints, all_modules
from dimos.robot.external_blueprints import (
    ExternalBlueprintError,
    is_namespaced_blueprint_name,
    resolve_external_blueprint_by_name,
)

all_names = sorted(set(all_blueprints.keys()) | set(all_modules.keys()))

# Optional dependencies that are allowed to be missing
OPTIONAL_DEPENDENCIES = {"pyzed", "geometry_msgs", "turbojpeg", "unitree_sdk2py"}
OPTIONAL_ERROR_SUBSTRINGS = {
    "Unable to locate turbojpeg library automatically",
    "ZED SDK not installed",
    "Descriptors cannot be created directly",
    # cockpit() blueprints without the [web] extra installed.
    "needs the web extra",
}


class OptionalDependencyError(ImportError):
    """A blueprint could not import because an optional dependency is missing."""


class MissingPackageError(ModuleNotFoundError):
    """A blueprint could not import because a dimos package is not installed."""


def class_name_to_registry_key(class_name: str) -> str:
    """Convert a CamelCase class name to its kebab-case registry key."""
    s = re.sub(r"([A-Z]+)([A-Z][a-z])", r"\1_\2", class_name)
    s = re.sub(r"([a-z0-9])([A-Z])", r"\1_\2", s)
    return s.lower().replace("_", "-")


def _raise_unknown(name: str, candidates: list[str]) -> NoReturn:
    msg = f"Unknown blueprint or module: {name!r}"
    suggestions = difflib.get_close_matches(name, candidates, n=5, cutoff=0.4)
    if suggestions:
        msg += f". Did you mean: {', '.join(suggestions)}?"
    raise ValueError(msg)


def get_blueprint_by_name(name: str) -> Blueprint | MetaBlueprint:
    if name not in all_blueprints:
        _raise_unknown(name, list(all_blueprints.keys()))
    module_path, attr = all_blueprints[name].split(":")
    try:
        module = __import__(module_path, fromlist=[attr])
    except ModuleNotFoundError as e:
        # The import stops at the first module that is missing, so this is its package.
        package = owner(e.name or "")
        if package is None:
            raise
        raise MissingPackageError(
            f"blueprint {name} needs {package}: pip install {package}", name=e.name
        ) from e
    return getattr(module, attr)  # type: ignore[no-any-return]


def load_blueprint(name: str) -> Blueprint | MetaBlueprint:
    """The named blueprint. Raises OptionalDependencyError when its extras are absent."""
    try:
        return get_blueprint_by_name(name)
    except ModuleNotFoundError as e:
        if e.name in OPTIONAL_DEPENDENCIES:
            raise OptionalDependencyError(str(e.name)) from e
        raise
    except Exception as e:
        message = str(e)
        if any(substring in message for substring in OPTIONAL_ERROR_SUBSTRINGS):
            raise OptionalDependencyError(message) from e
        raise


def get_module_by_name(name: str) -> Blueprint:
    if name not in all_modules:
        _raise_unknown(name, list(all_modules.keys()))
    module_path, class_name = all_modules[name].rsplit(".", 1)
    python_module = __import__(module_path, fromlist=[class_name])
    return getattr(python_module, class_name).blueprint()  # type: ignore[no-any-return]


def get_by_name(name: str) -> Blueprint | MetaBlueprint:
    if name in all_blueprints:
        return get_blueprint_by_name(name)
    elif name in all_modules:
        return get_module_by_name(name)
    elif is_namespaced_blueprint_name(name):
        return resolve_external_blueprint_by_name(name)
    else:
        _raise_unknown(name, all_names)


def _fail_or_exit(name: str, candidates: list[str]) -> NoReturn:
    typer.echo(typer.style(f"Unknown blueprint or module: {name}", fg=typer.colors.RED), err=True)
    suggestions = difflib.get_close_matches(name, candidates, n=5, cutoff=0.4)
    if suggestions:
        typer.echo("Did you mean one of these?", err=True)
        for s in suggestions:
            typer.echo(f"  {s}", err=True)
    raise typer.Exit(1)


def _exit_with_error(message: str) -> NoReturn:
    typer.echo(typer.style(message, fg=typer.colors.RED), err=True)
    raise typer.Exit(1)


def get_by_name_or_exit(name: str) -> Blueprint | MetaBlueprint:
    if name in all_blueprints:
        try:
            return get_blueprint_by_name(name)
        except MissingPackageError as exc:
            _exit_with_error(str(exc))
    elif name in all_modules:
        return get_module_by_name(name)
    elif is_namespaced_blueprint_name(name):
        try:
            return resolve_external_blueprint_by_name(name)
        except ExternalBlueprintError as exc:
            _exit_with_error(str(exc))
    else:
        _fail_or_exit(name, all_names)


def get_module_by_name_or_exit(name: str) -> Blueprint:
    if name not in all_modules:
        _fail_or_exit(name, list(all_modules.keys()))
    return get_module_by_name(name)
