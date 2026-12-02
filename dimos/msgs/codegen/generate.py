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

from dimos.msgs.codegen.lcm_rust_gen import generate_crate

# dimensionalOS's lcm fork: its python output carries msg_name, __slots__ and typed fields.
LCM_GEN_FLAKE = "github:dimensionalOS/lcm/25319d8e4c5a835d9a5fb103db0286afbbc1f09e#lcmgen"

REPO_ROOT = Path(__file__).resolve().parents[3]
LCM_DIR = REPO_ROOT / "dimos" / "messages"
PYTHON_DIR = REPO_ROOT / "dimos" / "msgs" / "raw"
CPP_DIR = REPO_ROOT / "native" / "cpp" / "msgs"
RUST_CRATE = REPO_ROOT / "native" / "rust" / "dimos-msgs"


def lcm_gen() -> Path:
    built = subprocess.run(
        ["nix", "build", "--no-link", "--print-out-paths", LCM_GEN_FLAKE],
        check=True,
        capture_output=True,
        text=True,
    )
    return Path(built.stdout.split()[0]) / "bin" / "lcm-gen"


def relative_imports(source: str, package: str, packages: set[str]) -> str:
    """Rewrite lcm-gen's top-level `import <package>` so the tree imports from wherever it lives."""
    siblings: set[str] = set()

    def strip_package(match: re.Match[str]) -> str:
        siblings.add(match.group(1))
        return match.group(1)

    lines = []
    for line in source.splitlines(keepends=True):
        imported = re.fullmatch(r"import (\w+)\n", line)
        if imported and imported.group(1) == package:
            lines.append("<siblings>")
        elif imported and imported.group(1) in packages:
            lines.append(f"from .. import {imported.group(1)}\n")
        elif line.strip().startswith("msg_name = "):
            lines.append(line)
        else:
            lines.append(re.sub(rf"\b{package}\.([A-Z]\w*)", strip_package, line))
    own_class = re.search(r"^class (\w+)", source, re.MULTILINE)
    siblings.discard(own_class.group(1) if own_class else "")
    sibling_imports = "".join(f"from .{name} import {name}\n" for name in sorted(siblings))
    return "".join(sibling_imports if line == "<siblings>" else line for line in lines)


def generate_python(generator: Path, sources: list[Path]) -> None:
    shutil.rmtree(PYTHON_DIR, ignore_errors=True)
    subprocess.run(
        [generator, "--python", "--ppath", PYTHON_DIR, *sources],
        check=True,
        stdout=subprocess.DEVNULL,
    )
    packages = {path.name for path in PYTHON_DIR.iterdir()}
    for path in sorted(PYTHON_DIR.glob("*/*.py")):
        if path.name != "__init__.py":
            path.write_text(relative_imports(path.read_text(), path.parent.name, packages))
    subprocess.run([sys.executable, "-m", "ruff", "format", "--quiet", PYTHON_DIR], check=True)


def generate_cpp(generator: Path, sources: list[Path]) -> None:
    shutil.rmtree(CPP_DIR, ignore_errors=True)
    subprocess.run(
        [generator, "--cpp", "--cpp-hpath", CPP_DIR, *sources],
        check=True,
        stdout=subprocess.DEVNULL,
    )


def generate_rust() -> None:
    # tests/ and Cargo.lock are hand-written; the generator owns src/ and Cargo.toml.
    shutil.rmtree(RUST_CRATE / "src", ignore_errors=True)
    generate_crate(LCM_DIR, RUST_CRATE)
    subprocess.run(["cargo", "fmt", "--manifest-path", RUST_CRATE / "Cargo.toml"], check=True)


def main() -> None:
    generator = lcm_gen()
    sources = sorted(LCM_DIR.glob("*/*.lcm"))
    generate_python(generator, sources)
    generate_cpp(generator, sources)
    generate_rust()


if __name__ == "__main__":
    main()
