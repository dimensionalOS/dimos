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

from collections.abc import Collection, Iterator, Sequence
from contextlib import contextmanager
from importlib import import_module
from importlib.machinery import PathFinder
from importlib.metadata import PackageNotFoundError, distribution, packages_distributions
from importlib.util import find_spec
import pkgutil
import re
import sys

import packaging.markers as markers
from packaging.requirements import Requirement
from packaging.utils import canonicalize_name

if sys.version_info >= (3, 11):
    import tomllib
else:
    import tomli as tomllib

from dimos import DIMOS_PROJECT_ROOT
from dimos.core.packages import REGISTRY, install_command


class MissingExtraError(ImportError):
    """An active module could not start because a dependency is missing."""


def _owner(cls: type) -> str | None:
    # Several packages can require the same import, under different extras. Look up
    # the declaring module in the per-package registries only on a failed check.
    path = f"{cls.__module__}.{cls.__qualname__}"
    for info in pkgutil.iter_modules(import_module(REGISTRY).__path__):
        try:
            registry = import_module(f"{REGISTRY}.{info.name}")
        except ModuleNotFoundError:
            continue
        if path in registry.all_modules.values():
            return "app" if info.name == "app" else f"dimos-{info.name}"
    return None


def _requirements(owner: str) -> tuple[list[Requirement], list[str]]:
    """Read Requires-Dist and Provides-Extra, including from an uninstalled member."""
    try:
        package = distribution(owner)
        if installed := package.requires:
            provided_extras = package.metadata.get_all("Provides-Extra") or []
            return list(map(Requirement, installed)), provided_extras
    except (PackageNotFoundError, OSError, ValueError):
        pass

    manifest = DIMOS_PROJECT_ROOT / "packages" / owner / "python/pyproject.toml"
    try:
        with manifest.open("rb") as source:
            project = tomllib.load(source)["project"]
        if project.get("name") != owner:
            return [], []
        requirements = list(map(Requirement, project.get("dependencies", [])))
        extras = project.get("optional-dependencies", {})
        for extra, entries in extras.items():
            for requirement in map(Requirement, entries):
                # Group an existing "or" before adding the extra condition.
                condition = f"({requirement.marker}) and " if requirement.marker else ""
                requirement.marker = markers.Marker(f'{condition}extra == "{extra}"')
                requirements.append(requirement)
        return requirements, list(extras)
    except (OSError, ValueError, KeyError):
        return [], []


# Match exact distribution names, python-<mod> packages, and <mod>-* variants (e.g. gtsam-extended, warp-lang).
def _matches_requirement(req_name: str, root: str, installed: Collection[str]) -> bool:
    return (
        req_name in installed
        or (root == "cv2" and req_name == "opencv-contrib-python")
        or req_name in {root, f"python-{root}"}
        or req_name.startswith(f"{root}-")
    )


def _install_hint(owner: str, choices: str, extras: Collection[str] = ()) -> str:
    if extras:
        commands = [install_command(owner, extra=extra) for extra in sorted(extras)]
    else:
        commands = [install_command(owner)]
    if None in commands:
        return f"Use {choices} from a dimOS source checkout. The application is not on PyPI."
    instructions = " or ".join(f"`{command}`" for command in commands)
    return f"Install {choices} with {instructions}."


@contextmanager
def explain_missing_extra(cls: type, *, owner: str | None = None) -> Iterator[None]:
    """Name the package or extra providing a module's missing import."""
    try:
        yield
    except ModuleNotFoundError as error:
        module = error.name
        top = (module or "").partition(".")[0]
        if not module or top == "dimos":
            raise
        owner = owner or _owner(cls)
        if owner is None:
            raise
        requirements, provided_extras = _requirements(owner)
        if not requirements:
            raise

        root = canonicalize_name(top)
        try:
            installed: set[str] = {
                canonicalize_name(distribution_name)
                for distribution_name in packages_distributions().get(top, ())
            }
        except (PackageNotFoundError, OSError, ValueError):
            # Unreadable dist-info can also prevent building the global import map.
            installed = set()
        extras: set[str] = set()
        declared: set[str] = set()
        environments: set[str] = set()
        for requirement in requirements:
            req_name = canonicalize_name(requirement.name)
            if req_name.startswith("dimos-") or not _matches_requirement(req_name, root, installed):
                continue
            marker = requirement.marker
            if marker is None or marker.evaluate({"extra": ""}):
                raise MissingExtraError(
                    f"Missing {module!r}. {_install_hint(owner, owner)}"
                ) from error
            condition = re.sub(r'\bextra == "[^"]+" and | and extra == "[^"]+"', "", str(marker))
            environments.add(f"{requirement.name} requires {condition}")
            declared.update(re.findall(r'\bextra == "([^"]+)"', str(marker)))
            for extra in provided_extras or declared:
                if marker.evaluate({"extra": extra}):
                    extras.add(extra)
        if not (extras or declared):
            raise

        choices = " or ".join(f"'{owner}[{extra}]'" for extra in sorted(extras or declared))
        if not extras:
            environment = markers.default_environment()
            raise MissingExtraError(
                f"Missing {module!r}. Provided by {choices}, with no compatible build "
                f"for Python {environment['python_version']} on {environment['sys_platform']} "
                f"{environment['platform_machine']}. {' or '.join(sorted(environments))}. "
                "Switch to a supported dimOS environment before installing the extra."
            ) from error
        raise MissingExtraError(
            f"Missing {module!r}. {_install_hint(owner, choices, extras)}"
        ) from error


def _check_import(name: str, paths: dict[str, Sequence[str] | None]) -> None:
    if name in paths:
        return
    parent, _, component = name.rpartition(".")
    if parent:
        _check_import(parent, paths)
    if name in sys.modules:
        loaded = sys.modules[name]
        if loaded is not None:
            paths[name] = getattr(loaded, "__path__", None)
            return
    else:
        # util.find_spec("parent.child") would execute the parent's __init__.
        if not parent:
            spec = find_spec(name)
        elif (search_path := paths[parent]) is not None:
            # Search one component at a time. A nested namespace spec for the
            # full name would look up its unimported parent in sys.modules.
            spec = PathFinder.find_spec(component, search_path)
        else:
            spec = None
        if spec is not None:
            paths[name] = spec.submodule_search_locations
            return
    raise ModuleNotFoundError(f"No module named {name!r}", name=name)


def check_imports(cls: type, *packages: str, owner: str | None = None) -> None:
    """Check specs without importing. Give the owner when another package declares the extra."""
    if not packages:
        return
    paths: dict[str, Sequence[str] | None] = {}
    with explain_missing_extra(cls, owner=owner):
        for package in packages:
            _check_import(package, paths)
