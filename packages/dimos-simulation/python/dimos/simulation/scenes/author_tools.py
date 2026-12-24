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

"""Discover ordinary Python reconstruction helpers without importing their modules."""

from __future__ import annotations

import ast
from importlib import resources
from pathlib import Path
from typing import Literal, TypedDict

Category = Literal["measure", "author", "local"]


class Tool(TypedDict):
    """A public function that an author can inspect and import in a scene program."""

    category: Category
    module: str
    name: str
    signature: str
    description: str
    source: str


def _functions(source: Path, module: str, category: Category) -> list[Tool]:
    tree = ast.parse(source.read_bytes(), filename=str(source))
    tools: list[Tool] = []
    for node in tree.body:
        if not isinstance(node, ast.FunctionDef) or node.name.startswith("_"):
            continue
        description = ast.get_docstring(node)
        if not description:
            continue
        signature = f"({ast.unparse(node.args)})"
        if node.returns:
            signature += f" -> {ast.unparse(node.returns)}"
        tools.append(
            Tool(
                category=category,
                module=module,
                name=node.name,
                signature=signature,
                description=description,
                source=str(source),
            )
        )
    return tools


def list_tools(workspace: Path | None = None) -> list[Tool]:
    """List installed helpers and documented functions from workspace/tools/*.py."""
    survey = resources.files("dimos.perception.survey")
    tools = []
    for name in ("measure", "alignment"):
        with resources.as_file(survey.joinpath(f"{name}.py")) as path:
            tools.extend(_functions(path, f"dimos.perception.survey.{name}", "measure"))
    tools.extend(
        _functions(
            Path(__file__).with_name("author.py"), "dimos.simulation.scenes.author", "author"
        )
    )
    if workspace is not None:
        for path in sorted((workspace.resolve() / "tools").glob("*.py")):
            if not path.stem.startswith("_"):
                tools += _functions(path, f"tools.{path.stem}", "local")
    return tools
