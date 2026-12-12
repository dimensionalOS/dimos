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

from pathlib import Path
import shutil
import subprocess

import pytest


def test_library_excludes_plain_opencv(tmp_path: Path) -> None:
    # Consume the exclusion file just as uv would, without installing the stack.
    script = """
        source "$1"
        PROJECT_DIR=$2 NON_INTERACTIVE=1 EXTRAS=unitree,cpu
        project_cmd() {
            while (( $# )); do
                if [[ "$1" == --excludes ]]; then cat "$2" > "$PROJECT_DIR/excludes"; fi
                shift
            done
        }
        do_install_library
    """
    subprocess.run(
        ["bash", "-c", script, "test", Path(__file__).with_name("install.sh"), tmp_path],
        check=True,
        stdin=subprocess.DEVNULL,
    )
    assert (tmp_path / "excludes").read_text().splitlines() == ["opencv-python"]


@pytest.mark.parametrize("relative_root", [False, True])
def test_graph_smoke_check_runs_in_installed_project(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, relative_root: bool
) -> None:
    scripts = tmp_path / "checkout" / "scripts"
    scripts.mkdir(parents=True)
    shutil.copyfile(Path(__file__).with_name("test-install.sh"), scripts / "test-install.sh")
    # Replace installation with a no-op; this test only exercises the smoke harness.
    (scripts / "install.sh").write_text("exit 0\n")
    install_root = tmp_path / "installed project"
    project = install_root / "library"
    bin_dir = project / ".venv" / "bin"
    bin_dir.mkdir(parents=True)
    cli = bin_dir / "dimos"
    # Record the working directory at the requested graph output path.
    cli.write_text('#!/bin/bash\nset -eu\nprintf "%s\\n" "$PWD" > "$4"\n')
    cli.chmod(0o755)
    monkeypatch.setenv(
        "INSTALL_TEST_ROOT", "../installed project" if relative_root else str(install_root)
    )

    subprocess.run(
        ["bash", str(scripts / "test-install.sh"), "library"],
        cwd=scripts.parent,
        check=True,
        capture_output=True,
        text=True,
        timeout=10,
    )

    assert (install_root / "logs" / "graph.svg").read_text().strip() == str(project)
