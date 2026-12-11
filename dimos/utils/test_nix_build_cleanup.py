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

import os
from pathlib import Path
import shutil
import subprocess
import uuid

import pytest

from dimos.utils.nix_build_cleanup import built_path, free_replaced_build, nix_build_out_link

_BUILDS = """
{ nonce, version }:
let
  leaf = name: derivation {
    name = "${name}-${nonce}";
    system = builtins.currentSystem;
    builder = "/bin/sh";
    args = [ "-c" "echo ${name} > $out" ];
  };
  top = name: deps: derivation {
    name = "${name}-${nonce}";
    system = builtins.currentSystem;
    builder = "/bin/sh";
    args = [ "-c" "echo ${builtins.concatStringsSep " " deps} > $out" ];
  };
  aa = leaf "only-old";
  bb = leaf "shared-elsewhere";
  dd = leaf "kept-by-new";
in {
  build = if version == "old" then top "build-old" [ aa bb dd ] else top "build-new" [ dd ];
  other = top "other-user" [ bb ];
  unrelated = leaf "never-needed";
}
"""


def test_out_link_of_a_build_command(tmp_path: Path) -> None:
    assert nix_build_out_link("nix build -L path:.#thor", tmp_path) == tmp_path / "result"
    assert nix_build_out_link("nix build -o out path:.", tmp_path) == tmp_path / "out"
    assert nix_build_out_link("nix build --no-link path:.", tmp_path) is None
    assert nix_build_out_link("cargo build --release", tmp_path) is None


@pytest.mark.skipif(shutil.which("nix") is None, reason="needs nix")
def test_rebuild_frees_only_what_the_old_build_alone_used(tmp_path: Path) -> None:
    expr = tmp_path / "builds.nix"
    expr.write_text(_BUILDS)
    nonce = uuid.uuid4().hex[:12]

    def build(attr: str, version: str, link: str | None) -> str:
        where = ["--out-link", str(tmp_path / link)] if link else ["--no-link"]
        return subprocess.run(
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

    def dependency(build_path: str, name: str) -> str:
        return next(word for word in Path(build_path).read_text().split() if name in word)

    build("other", "old", "other-root")
    unrelated = build("unrelated", "old", None)
    old = build("build", "old", "result")
    assert built_path(tmp_path / "result") == old
    only_old, shared = dependency(old, "only-old"), dependency(old, "shared-elsewhere")
    new = build("build", "new", "result")

    free_replaced_build(old, new)

    assert not os.path.exists(old)
    assert not os.path.exists(only_old)
    assert os.path.exists(shared)
    assert os.path.exists(dependency(new, "kept-by-new"))
    assert os.path.exists(unrelated)
