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

"""Name the dimos package to install when an import does not find one of its modules."""

from collections.abc import Iterator
from contextlib import contextmanager
from importlib.metadata import PackageNotFoundError, version
from importlib.util import find_spec
from pathlib import Path
import shlex

from dimos import DIMOS_PROJECT_ROOT, IS_CHECKOUT

# Every package lists its blueprints and modules in a file of this folder, named after it.
REGISTRY = "dimos.registry"
CORE = "dimos-core"


def installed_version(distribution: str) -> str | None:
    """None when it is not installed. A bare checkout has no distribution at all."""
    try:
        return version(distribution)
    except PackageNotFoundError:
        return None


def missing_package(error: ImportError) -> str | None:
    """The dimos package that is not installed and has the module an import did not find.

    A package that imports a module of another one as an option lists it in its registry
    file. So the name is known for every import that a package here can try.
    """
    # Not at the top of the file: dimos.robot.all_blueprints imports this module.
    from dimos.robot.all_blueprints import optional_imports

    missing = error.name or ""
    # Python names the first folder that is not there, which can be a parent of the module.
    packages = {
        package
        for module, package in optional_imports.items()
        if module == missing or module.startswith(f"{missing}.")
    }
    for package in sorted(packages):
        if installed_version(package) is not None:
            continue
        # Source checkouts can provide the package without distribution metadata.
        if find_spec(f"{REGISTRY}.{package.removeprefix('dimos-')}") is None:
            return package
    return None


def install_command(package: str, *, extra: str | None = None) -> str | None:
    """The command that installs a dimos package into this environment.

    A plain `uv sync` of a checkout installs every package. Only a sync of one package
    leaves others out, so the command adds the missing one and keeps the rest as it is.
    uv finds the checkout from the working directory, so from outside the checkout the
    command names it. The private application has no install command outside a checkout.
    """
    if not IS_CHECKOUT:
        if package == "app":
            return None
        core_version = installed_version(CORE)
        requirement = f"{package}[{extra}]" if extra else package
        if core_version:
            requirement += f"=={core_version}"
        return f"pip install {shlex.quote(requirement)}"
    target = f"--package {package}"
    if extra:
        target += f" --extra {extra}"
    if Path.cwd().is_relative_to(DIMOS_PROJECT_ROOT):
        return f"uv sync {target} --inexact"
    project = shlex.quote(str(DIMOS_PROJECT_ROOT))
    return f"uv sync --project {project} {target} --inexact"


class MissingPackageError(ModuleNotFoundError):
    """An import failed because a dimos package is not installed."""


@contextmanager
def name_missing_package(what: str) -> Iterator[None]:
    """Name the dimos package to install when an import in the block does not find it.

    `what` starts the message: "<what> needs dimos-mapping: pip install dimos-mapping".
    In a checkout the command is the one of `install_command()`.
    Any other failed import passes through unchanged.
    """
    try:
        yield
    except ModuleNotFoundError as error:
        package = missing_package(error)
        if package is None:
            raise
        hint = install_command(package) or "use a dimOS source checkout"
        raise MissingPackageError(f"{what} needs {package}: {hint}", name=error.name) from error
