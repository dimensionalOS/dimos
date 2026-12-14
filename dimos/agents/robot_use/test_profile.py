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

"""The robot-use profile's manual against the robot API it documents.

The model learns the robot API only from ``profile/SKILL.md``, written by hand, not from the
methods' own signatures as it would for a skill. These tests keep the two in step: every
method is documented, and every documented call has the method's parameters, in order, with
their kinds and defaults.
"""

from __future__ import annotations

import ast
import inspect
from pathlib import Path
import re
from typing import Any

import pytest

from dimos.agents.robot_use import types as api
from dimos.agents.robot_use.robot_use_module import RobotUseModule

MANUAL = Path(__file__).parent / "profile" / "SKILL.md"

#: A documented call: `robot.<name>(...)` inside backticks.
_CALL = re.compile(r"`robot\.([a-z_]+)\(")

Parameter = tuple[str, str, Any]
_NO_DEFAULT = "<no default>"


def _documented_calls() -> list[tuple[str, str]]:
    """Each ``robot.<name>(<arguments>)`` in the manual: the name and its argument text."""
    text = MANUAL.read_text()
    calls = []
    for match in _CALL.finditer(text):
        depth, end = 1, match.end()
        while depth:
            depth += {"(": 1, ")": -1}.get(text[end], 0)
            end += 1
        calls.append((match.group(1), text[match.end() : end - 1].strip()))
    return calls


def _documented_parameters(arguments: str) -> list[Parameter]:
    """The parameters a documented argument list names: name, kind and default."""
    tree = ast.parse(f"def f({arguments}): pass").body[0]
    assert isinstance(tree, ast.FunctionDef)
    args = tree.args
    positional = args.args
    defaults = [_NO_DEFAULT] * (len(positional) - len(args.defaults)) + [
        ast.literal_eval(d) for d in args.defaults
    ]
    keyword = [
        (a.arg, "keyword", _NO_DEFAULT if d is None else ast.literal_eval(d))
        for a, d in zip(args.kwonlyargs, args.kw_defaults, strict=True)
    ]
    return [(a.arg, "positional", d) for a, d in zip(positional, defaults, strict=True)] + keyword


def _parameters(name: str) -> list[Parameter]:
    """The parameters of ``RobotUseModule.<name>``, as the agent's call reaches them."""
    kinds = {
        inspect.Parameter.POSITIONAL_OR_KEYWORD: "positional",
        inspect.Parameter.KEYWORD_ONLY: "keyword",
    }
    parameters = list(inspect.signature(getattr(RobotUseModule, name)).parameters.values())[1:]
    return [
        (
            p.name,
            kinds[p.kind],
            _NO_DEFAULT if p.default is inspect.Parameter.empty else p.default,
        )
        for p in parameters
    ]


def test_the_manual_documents_every_robot_api_method() -> None:
    documented = {name for name, _ in _documented_calls()}
    assert sorted(set(api.PUBLIC_METHODS) - documented) == []
    assert sorted(documented - set(api.PUBLIC_METHODS)) == []


@pytest.mark.parametrize(
    ("name", "arguments"), _documented_calls(), ids=lambda value: str(value)[:40]
)
def test_each_documented_call_matches_the_method(name: str, arguments: str) -> None:
    """A documented call lists the method's parameters in order, with their kinds and
    defaults. One ending in ``...`` lists a leading part ("takes the same arguments")."""
    partial = arguments.endswith("...")
    if partial:
        arguments = arguments.removesuffix("...").rstrip().rstrip(",")
    try:
        documented = _documented_parameters(arguments)
    except SyntaxError as error:
        pytest.fail(
            f"robot.{name}({arguments}) in {MANUAL.name} is not a Python signature: {error}"
        )
    actual = _parameters(name)
    assert documented == (actual[: len(documented)] if partial else actual)
