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

from collections.abc import Callable
import importlib
from pathlib import Path
import runpy
from textwrap import dedent

import pytest
import typer
from typer.main import get_group
from typer.testing import CliRunner

from dimos.cli import dimos as cli
from dimos.cli.plugins import add_commands
from dimos.robot.all_blueprints import all_commands

# What dimos/cli/dimos.py may register itself. Every other command is a file in the
# subcommands/ folder of its package. See docs/development/packages.md.
CORE_COMMANDS = {
    "cache",
    "docs",
    "graph",
    "hardware",
    "host",
    "lcmspy",
    "list",
    "log",
    "mem",
    "record",
    "restart",
    "run",
    "shell",
    "show-config",
    "spy",
    "status",
    "stop",
    "top",
    "topic",
}

HELLO = """
    def main(name: str) -> None:
        \"\"\"Greet somebody.\"\"\"
        print(f"hello {name}")
"""


@pytest.fixture
def root() -> typer.Typer:
    """A small stand-in for the dimos app, with one group of its own."""
    app = typer.Typer(no_args_is_help=True)
    app.command()(lambda: print("status"))
    app.add_typer(typer.Typer(help="Hardware tools", no_args_is_help=True), name="hardware")
    return app


WriteCommands = Callable[[str, dict[str, str]], dict[str, str]]


@pytest.fixture
def write_commands(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> WriteCommands:
    """Write one file per command, as a package does, and return what its registry lists."""
    monkeypatch.syspath_prepend(tmp_path.parent)

    def write(package: str, sources: dict[str, str]) -> dict[str, str]:
        commands = {}
        for name, source in sources.items():
            words = [package, "subcommands", *name.replace("-", "_").split()]
            file = tmp_path.joinpath(*words).with_suffix(".py")
            file.parent.mkdir(parents=True, exist_ok=True)
            file.write_text(dedent(source))
            commands[name] = ".".join([tmp_path.name, *words])
        return commands

    return write


def test_dimos_registers_only_the_commands_of_core(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr("dimos.robot.all_blueprints.all_commands", {})
    group = get_group(runpy.run_path(cli.__file__)["main"])

    assert set(group.commands) == CORE_COMMANDS
    # A group of core that the packages fill.
    hardware = group.commands["hardware"]
    assert isinstance(hardware, typer.core.TyperGroup)
    assert hardware.commands == {}


def test_every_command_of_the_registry_loads() -> None:
    # A command that fails to import still shows in --help, so nothing else notices it.
    for name, module_path in all_commands.items():
        module = importlib.import_module(module_path)
        assert hasattr(module, "app") or hasattr(module, "main"), name


def test_a_main_function_is_a_command_and_an_app_is_a_group(
    root: typer.Typer, write_commands: WriteCommands
) -> None:
    add_commands(
        root,
        write_commands(
            "mapping",
            {
                "say-hello": HELLO,
                "tools": """
                    import typer

                    app = typer.Typer(help="Small tools")

                    @app.command()
                    def first() -> None:
                        print("first tool")

                    @app.command()
                    def second() -> None:
                        print("second tool")
                """,
            },
        ),
    )
    runner = CliRunner()

    listing = runner.invoke(root, ["--help"]).output
    assert "Greet somebody." in listing
    assert "Small tools" in listing
    assert runner.invoke(root, ["say-hello", "Ada"]).output == "hello Ada\n"
    assert runner.invoke(root, ["tools", "second"]).output == "second tool\n"


def test_a_command_goes_below_the_group_its_name_gives(
    root: typer.Typer, write_commands: WriteCommands
) -> None:
    tools = """
        import typer

        def initialize():
            print("ready")

        app = typer.Typer(callback=initialize)
        app.command("first")(lambda: print("first tool"))
    """
    add_commands(
        root,
        {
            **write_commands("mapping", {"tools": tools}),
            # Python cannot import a folder next to a file of its name, so a command below
            # the group of a package comes from another package.
            **write_commands("unitree", {"hardware arm": HELLO, "tools extra": HELLO}),
        },
    )
    runner = CliRunner()

    assert "arm" in runner.invoke(root, ["hardware", "--help"]).output
    assert runner.invoke(root, ["hardware", "arm", "Ada"]).output == "hello Ada\n"
    assert runner.invoke(root, ["tools", "first"]).output == "ready\nfirst tool\n"
    assert runner.invoke(root, ["tools", "extra", "Ada"]).output == "ready\nhello Ada\n"


def test_a_plugin_cannot_replace_an_existing_command_or_group(
    root: typer.Typer, write_commands: WriteCommands, capsys: pytest.CaptureFixture[str]
) -> None:
    maps = typer.Typer()

    @maps.command()
    def show_map() -> None:
        typer.echo("original map")

    root.add_typer(maps, name="map")
    add_commands(root, write_commands("unitree", {"hardware": HELLO, "map show-map": HELLO}))

    warnings = capsys.readouterr().err
    assert "`dimos hardware` is already registered" in warnings
    assert "`dimos map show-map` is already registered" in warnings
    runner = CliRunner()
    assert "Hardware tools" in runner.invoke(root, ["hardware", "--help"]).output
    assert runner.invoke(root, ["map", "show-map"]).output == "original map\n"


def test_an_app_with_one_command_is_that_command(
    root: typer.Typer, write_commands: WriteCommands
) -> None:
    add_commands(
        root,
        write_commands(
            "mapping",
            {
                "viewer": """
                    import typer

                    app = typer.Typer()

                    @app.command(
                        context_settings={"allow_extra_args": True, "ignore_unknown_options": True}
                    )
                    def main(ctx: typer.Context) -> None:
                        \"\"\"Pass every argument on.\"\"\"
                        print(ctx.args)
                """
            },
        ),
    )

    result = CliRunner().invoke(root, ["viewer", "web", "--port", "1"])

    assert result.output == "['web', '--port', '1']\n"


def test_a_command_that_fails_to_import_is_listed_and_says_why(
    root: typer.Typer, write_commands: WriteCommands
) -> None:
    add_commands(
        root,
        {
            **write_commands(
                "mapping",
                {
                    "broken": "import a_library_that_is_not_installed",
                    "hardware broken": "raise RuntimeError('no such bus')",
                    "say-hello": HELLO,
                },
            ),
            **write_commands("unitree", {"broken part": HELLO}),
        },
    )
    runner = CliRunner()

    listing = runner.invoke(root, ["--help"])
    assert listing.exit_code == 0
    assert "`dimos broken` failed to load." in listing.output
    assert runner.invoke(root, ["say-hello", "Ada"]).output == "hello Ada\n"

    for arguments, error in (
        (["broken", "--fast", "now"], "No module named 'a_library_that_is_not_installed'"),
        (["broken", "part", "Ada"], "No module named 'a_library_that_is_not_installed'"),
        (["hardware", "broken"], "RuntimeError: no such bus"),
    ):
        result = runner.invoke(root, arguments)
        assert result.exit_code == 1
        assert error in result.output
