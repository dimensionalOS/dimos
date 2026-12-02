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

"""Regenerate the message code from dimos/messages; run `python -m dimos.msgs.codegen.generate` at the repo root."""

from pathlib import Path
import re
import shutil
import subprocess
import sys

# dimensionalOS's lcm fork: its python output carries msg_name, __slots__ and typed fields.
LCM_GEN_FLAKE = "github:dimensionalOS/lcm/25319d8e4c5a835d9a5fb103db0286afbbc1f09e#lcmgen"

REPO_ROOT = Path(__file__).resolve().parents[3]
LCM_DIR = REPO_ROOT / "dimos" / "messages"
PYTHON_DIR = REPO_ROOT / "dimos" / "msgs" / "raw"
CPP_DIR = REPO_ROOT / "native" / "cpp" / "msgs"


def lcm_gen() -> Path:
    built = subprocess.run(
        ["nix", "build", "--no-link", "--print-out-paths", LCM_GEN_FLAKE],
        check=True,
        capture_output=True,
        text=True,
    )
    return Path(built.stdout.split()[0]) / "bin" / "lcm-gen"


def relative_imports(source: str, package: str, packages: set[str]) -> str:
    """Point lcm-gen's `import <package>` lines at each type's own module, since the packages have no __init__.py."""
    own_class = re.search(r"^class (\w+)", source, re.MULTILINE)
    own_name = own_class.group(1) if own_class else ""
    used: dict[tuple[str, str], str] = {}

    def to_local_name(match: re.Match[str]) -> str:
        key = (match.group(1), match.group(2))
        if key not in used:
            used[key] = match.group(2)
        return used[key]

    referenced = re.findall(rf"(?<![\"\w.])({'|'.join(sorted(packages))})\.([A-Z]\w*)", source)
    names = [name for _, name in set(referenced)]
    for imported_package, name in set(referenced):
        if names.count(name) > 1 or (imported_package != package and name == own_name):
            used[(imported_package, name)] = f"{imported_package}_{name}"

    lines = []
    for line in source.splitlines(keepends=True):
        imported = re.fullmatch(r"import (\w+)\n", line)
        if imported and imported.group(1) in packages:
            if "<imports>" not in lines:
                lines.append("<imports>")
        elif line.strip().startswith(("msg_name = ", "#")):
            lines.append(line)
        else:
            lines.append(
                re.sub(
                    rf"(?<![\"\w.])({'|'.join(sorted(packages))})\.([A-Z]\w*)", to_local_name, line
                )
            )
    imports = ""
    for (imported_package, name), local_name in sorted(used.items()):
        if imported_package == package and name == own_name:
            continue
        module = f".{name}" if imported_package == package else f"..{imported_package}.{name}"
        alias = "" if local_name == name else f" as {local_name}"
        imports += f"from {module} import {name}{alias}\n"
    return "".join(imports if line == "<imports>" else line for line in lines)


def generate_python(generator: Path, sources: list[Path]) -> None:
    shutil.rmtree(PYTHON_DIR, ignore_errors=True)
    subprocess.run(
        [generator, "--python", "--ppath", PYTHON_DIR, *sources],
        check=True,
        stdout=subprocess.DEVNULL,
    )
    packages = {path.name for path in PYTHON_DIR.iterdir()}
    for path in sorted(PYTHON_DIR.glob("*/*.py")):
        if path.name == "__init__.py":
            # dimos has no __init__.py files, so the generated packages stay namespace packages.
            path.unlink()
        else:
            path.write_text(relative_imports(path.read_text(), path.parent.name, packages))
    subprocess.run([sys.executable, "-m", "ruff", "format", "--quiet", PYTHON_DIR], check=True)


def generate_cpp(generator: Path, sources: list[Path]) -> None:
    shutil.rmtree(CPP_DIR, ignore_errors=True)
    subprocess.run(
        [generator, "--cpp", "--cpp-hpath", CPP_DIR, *sources],
        check=True,
        stdout=subprocess.DEVNULL,
    )


def main() -> None:
    generator = lcm_gen()
    sources = sorted(LCM_DIR.glob("*/*.lcm"))
    generate_python(generator, sources)
    generate_cpp(generator, sources)


if __name__ == "__main__":
    main()
