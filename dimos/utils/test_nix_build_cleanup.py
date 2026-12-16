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

from dimos.utils.nix_build_cleanup import free_old_build, nix_build_of

# Plain store files: old uses AA, BB and DD; new uses DD; another root keeps BB.
_FILES = """{ nonce }: let f = name: text: builtins.toFile "${name}-${nonce}" text; in rec {
  aa = f "aa" "a"; bb = f "bb" "b"; dd = f "dd" "d";
  old = f "old" "${aa} ${bb} ${dd}"; new = f "new" "${dd}"; other = f "other" "${bb}";
}"""


@pytest.mark.skipif(shutil.which("nix") is None, reason="needs nix")
def test_rebuild_deletes_only_what_the_old_build_alone_used(tmp_path: Path) -> None:
    (tmp_path / "files.nix").write_text(_FILES)
    nonce = uuid.uuid4().hex[:12]
    paths = {}
    for name in ("aa", "bb", "dd", "old", "new", "other"):
        link = ["--out-link", str(tmp_path / name)] if name in ("new", "other") else ["--no-link"]
        paths[name] = subprocess.run(
            [
                "nix",
                "build",
                "--file",
                str(tmp_path / "files.nix"),
                name,
                "--argstr",
                "nonce",
                nonce,
                "--print-out-paths",
                *link,
            ],
            check=True,
            capture_output=True,
            text=True,
        ).stdout.strip()
    try:
        free_old_build(paths["old"], paths["new"])
        assert [os.path.exists(paths[name]) for name in ("old", "aa", "bb", "dd")] == [
            False,
            False,
            True,
            True,
        ]
    finally:
        for name in ("new", "other"):
            (tmp_path / name).unlink()
        alive = [path for path in paths.values() if os.path.exists(path)]
        subprocess.run(["nix", "store", "delete", *alive], capture_output=True)


@pytest.mark.skipif(shutil.which("nix") is None, reason="needs nix")
def test_nix_build_of_finds_the_store_path_behind_any_link(tmp_path: Path) -> None:
    store_path = subprocess.run(
        [
            "nix",
            "build",
            "--expr",
            'builtins.toFile "x" "x"',
            "--impure",
            "--print-out-paths",
            "-o",
            str(tmp_path / "out"),
        ],
        check=True,
        capture_output=True,
        text=True,
    ).stdout.strip()
    plain = tmp_path / "plain"
    plain.write_text("x")
    assert [nix_build_of(str(tmp_path / "out")), nix_build_of(str(plain))] == [store_path, None]
