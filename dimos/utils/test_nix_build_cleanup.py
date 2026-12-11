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

from collections.abc import Iterator
import os
from pathlib import Path
import shutil
import subprocess
import uuid

import pytest

from dimos.utils.nix_build_cleanup import free_replaced_build, nix_build_result

# Plain store files, not derivations: nothing runs a builder, so a build sandbox can't break it.
_BUILDS = """
{ nonce, version }:
let
  file = name: text: builtins.toFile "${name}-${nonce}" text;
  aa = file "only-old" "a";
  bb = file "shared-elsewhere" "b";
  dd = file "kept-by-new" "d";
in {
  build = if version == "old" then file "build-old" "${aa} ${bb} ${dd}" else file "build-new" "${dd}";
  other = file "other-user" "${bb}";
  unrelated = file "never-needed" "c";
}
"""


def test_result_of_a_build_command(tmp_path: Path) -> None:
    (tmp_path / "result").symlink_to(tmp_path / "default-build")
    (tmp_path / "out").symlink_to(tmp_path / "named-build")
    (tmp_path / "default-build").touch()
    (tmp_path / "named-build").touch()
    assert nix_build_result("nix build -L path:.#thor", tmp_path) == str(tmp_path / "default-build")
    assert nix_build_result("nix build -o out path:.", tmp_path) == str(tmp_path / "named-build")
    assert nix_build_result("nix build --no-link path:.", tmp_path) is None
    assert nix_build_result("cargo build --release", tmp_path) is None


@pytest.fixture
def made(tmp_path: Path) -> Iterator[list[str]]:
    """Store paths the test makes; deleted with their closures afterwards."""
    paths: list[str] = []
    yield paths
    for link in tmp_path.iterdir():
        if link.is_symlink():
            link.unlink()
    alive = [path for path in paths if os.path.exists(path)]
    subprocess.run(["nix", "store", "delete", "--recursive", *alive], capture_output=True)


@pytest.mark.skipif(shutil.which("nix") is None, reason="needs nix")
def test_rebuild_frees_only_what_the_old_build_alone_used(tmp_path: Path, made: list[str]) -> None:
    expr = tmp_path / "builds.nix"
    expr.write_text(_BUILDS)
    nonce = uuid.uuid4().hex[:12]

    def build(attr: str, version: str, link: str | None) -> str:
        where = ["--out-link", str(tmp_path / link)] if link else ["--no-link"]
        path = subprocess.run(
            [
                "nix",
                "build",
                "--file",
                str(expr),
                attr,
                "--argstr",
                "nonce",
                nonce,
                "--argstr",
                "version",
                version,
                "--print-out-paths",
                *where,
            ],
            check=True,
            capture_output=True,
            text=True,
        ).stdout.strip()
        made.append(path)
        return path

    def dependency(build_path: str, name: str) -> str:
        return next(word for word in Path(build_path).read_text().split() if name in word)

    build("other", "old", "other-root")
    unrelated = build("unrelated", "old", None)
    old = build("build", "old", "result")
    assert nix_build_result("nix build", tmp_path) == old
    only_old, shared = dependency(old, "only-old"), dependency(old, "shared-elsewhere")
    new = build("build", "new", "result")

    free_replaced_build(old, new)

    assert not os.path.exists(old)
    assert not os.path.exists(only_old)
    assert os.path.exists(shared)
    assert os.path.exists(dependency(new, "kept-by-new"))
    assert os.path.exists(unrelated)
