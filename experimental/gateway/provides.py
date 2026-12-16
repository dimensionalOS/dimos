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

"""Write the gateway's response schemas into dimos.yaml's `provides`, from its own OpenAPI: python -m experimental.gateway.provides [--check]"""

from __future__ import annotations

import math
from pathlib import Path
import re
import sys
from typing import TYPE_CHECKING, Any, cast

import yaml

if TYPE_CHECKING:
    from experimental.gateway.state import State

# Only the wheel has a package-local copy. Source and editable builds use the
# checked-in manifest, including during schema generation.
_PACKAGED = Path(__file__).resolve().with_name("dimos.yaml")
DIMOS_YAML = _PACKAGED if _PACKAGED.is_file() else _PACKAGED.parents[2] / "dimos.yaml"
# provides' operations and its components sit at these indents; what's generated is rewritten whole each time
INDENT = {"operation": 6, "responses": 8, "components": 2}
OPERATION = re.compile(rf"^ {{{INDENT['operation']}}}(get|post|put|patch|delete):\s*$")


def openapi() -> dict[str, Any]:
    from experimental.gateway.app import create_app

    # only its routes are read, so it needs no state
    return create_app(cast("State", None), background=False).openapi()


def block(key: str, value: Any) -> list[str]:
    text = yaml.safe_dump({key: value}, sort_keys=False, width=math.inf, allow_unicode=True)
    # a quoted scalar's blank line is blank with or without its indent, so none keeps trailing spaces
    return [(" " * INDENT[key] + line).rstrip() for line in text.splitlines()]


def without(lines: list[str], key: str) -> list[str]:
    """``lines`` with each ``key:`` block at its indent removed."""
    indent, kept, skipping = INDENT[key], [], False
    for line in lines:
        depth = len(line) - len(line.lstrip())
        if skipping and (not line.strip() or depth > indent):
            continue
        skipping = line == " " * indent + f"{key}:"
        if not skipping:
            kept.append(line)
    return kept


def generated(text: str, spec: dict[str, Any]) -> str:
    """dimos.yaml with each operation's `responses` and provides' `components` from ``spec``, all else as written."""
    lines = without(without(text.splitlines(), "responses"), "components")
    start = lines.index("provides:")
    # provides ends at the next top-level line (a comment above a key counts)
    end = next(
        line_index
        for line_index in range(start + 1, len(lines))
        if lines[line_index][:1] not in ("", " ")
    )
    out: list[str] = []
    path = method = None
    for line in lines[start + 1 : end]:
        # an operation's block ends at the next line indented as deep as its method or less
        if (
            method is not None
            and line.strip()
            and len(line) - len(line.lstrip()) <= INDENT["operation"]
        ):
            out.extend(block("responses", spec["paths"][path][method]["responses"]))
            method = None
        if re.match(r"^    /\S*:$", line):
            path = line.strip()[:-1]
        if OPERATION.match(line):
            method = line.strip()[:-1]
        out.append(line)
    if method is not None:
        out.extend(block("responses", spec["paths"][path][method]["responses"]))
    out.extend(block("components", spec["components"]))
    return "\n".join([*lines[: start + 1], *out, *lines[end:]]) + "\n"


def main(argv: list[str]) -> int:
    """Rewrite dimos.yaml; with --check, exit 1 instead if it differs from what would be written."""
    text = DIMOS_YAML.read_text()
    new = generated(text, openapi())
    if "--check" in argv:
        return int(new != text)
    if DIMOS_YAML == _PACKAGED:
        raise SystemExit("Regenerate dimos.yaml from the source checkout")
    DIMOS_YAML.write_text(new)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
