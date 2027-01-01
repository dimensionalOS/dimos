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

"""The commands that the dimos packages bring in their `subcommands/` folders.

The registry names the file of each command. A file defines `app`, a Typer app, or `main`,
a command function.
"""

from __future__ import annotations

from collections.abc import Callable
from copy import copy
from types import ModuleType

import typer
from typer.main import get_group

from dimos.robot.get_all_blueprints import import_registered

# Every argument reaches a command that failed to import, so it can say why.
_ANY_ARGUMENTS = {"allow_extra_args": True, "ignore_unknown_options": True}


def add_commands(root: typer.Typer, commands: dict[str, str]) -> None:
    """Add each command to the group its name gives: `hardware g1` goes below `hardware`."""
    registered: dict[typer.Typer, set[str]] = {}
    # In sorted order a group comes before the commands below it.
    for name, module_path in sorted(commands.items()):
        *groups, word = name.split()
        parent = _find_group(root, groups)
        if parent is None:
            # The file of the group failed to import. That command reports it.
            continue
        if parent not in registered:
            registered[parent] = set(get_group(parent).commands)
        if word in registered[parent]:
            typer.echo(f"Skipping {module_path}: `dimos {name}` is already registered.", err=True)
            continue
        registered[parent].add(word)
        try:
            _add(parent, word, import_registered(module_path, f"command {name}"))
        except Exception as error:
            parent.command(word, context_settings=_ANY_ARGUMENTS)(_unavailable(name, error))


def _find_group(app: typer.Typer, names: list[str]) -> typer.Typer | None:
    for name in names:
        found = next((group for group in app.registered_groups if group.name == name), None)
        if found is None or found.typer_instance is None:
            return None
        app = found.typer_instance
    return app


def _add(parent: typer.Typer, name: str, module: ModuleType) -> None:
    app: typer.Typer | None = getattr(module, "app", None)
    if app is None:
        parent.command(name)(module.main)
    elif (
        app.registered_callback
        or app.info.callback
        or app.registered_groups
        or len(app.registered_commands) != 1
    ):
        parent.add_typer(app, name=name)
    else:
        # Typer runs an app with one command and no callback as that command. So does this.
        command = copy(app.registered_commands[0])
        command.name = name
        parent.registered_commands.append(command)


def _unavailable(name: str, error: Exception) -> Callable[[], None]:
    """Stands in for a command that failed to import, so the others keep working."""
    message = f"`dimos {name}` failed to load. {type(error).__name__}: {error}"

    def main() -> None:
        typer.echo(f"Error: {message}", err=True)
        raise typer.Exit(1)

    main.__doc__ = message
    return main
