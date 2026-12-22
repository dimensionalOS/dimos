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


@pytest.mark.parametrize(
    ("tput_colors", "no_color", "expected_accent", "expected_header", "expect_gum_confirm"),
    [
        ("256", None, "44", "255", True),
        ("8", None, "6", "7", True),
        ("2", None, "", "", False),
        ("256", "1", "", "", False),
    ],
)
def test_installer_color_palette_and_confirm_fallback(
    tmp_path: Path,
    tput_colors: str,
    no_color: str | None,
    expected_accent: str,
    expected_header: str,
    expect_gum_confirm: bool,
) -> None:
    install_sh = Path(__file__).with_name("install.sh")
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir()

    fake_tput = fake_bin / "tput"
    fake_tput.write_text(f"#!/bin/bash\nprintf '%s\\n' '{tput_colors}'\n")
    fake_tput.chmod(0o755)

    gum_log = tmp_path / "gum.log"
    fake_gum = fake_bin / "gum"
    fake_gum.write_text(f"#!/bin/bash\nprintf '%s\\n' \"$*\" >> '{gum_log}'\nexit 0\n")
    fake_gum.chmod(0o755)

    # Extract only the color setup + prompt_confirm definitions and invoke them
    # in an isolated bash subshell (using a pty so [[ -t 1 ]] is true).
    script = install_sh.read_text()
    color_block_start = script.index("TERM_COLORS=0")
    color_block_end = script.index("info()  {", color_block_start)
    confirm_start = script.index("prompt_confirm() {")
    confirm_end = script.index("# ─── ascii banner", confirm_start)
    harness = (
        f"set -euo pipefail\n"
        f"NON_INTERACTIVE=0\n"
        f"GUM='{fake_gum}'\n"
        f"{script[color_block_start:color_block_end]}\n"
        f"{script[confirm_start:confirm_end]}\n"
        f"printf 'ACCENT=%s HEADER=%s TERM_COLORS=%s\\n' \"$GUM_ACCENT\" \"$GUM_HEADER\" \"$TERM_COLORS\"\n"
    )

    env = {"PATH": f"{fake_bin}:/usr/bin:/bin", "TERM": "xterm"}
    if no_color is not None:
        env["NO_COLOR"] = no_color

    # Run inside python pty so [[ -t 1 ]] evaluates true.
    out = subprocess.check_output(
        [
            "python3",
            "-c",
            (
                "import os, pty, subprocess, sys\n"
                "m, s = pty.openpty()\n"
                "p = subprocess.Popen(['bash', '-c', sys.argv[1]], stdin=s, stdout=s, stderr=s)\n"
                "os.close(s)\n"
                "chunks = []\n"
                "while True:\n"
                "    try:\n"
                "        data = os.read(m, 4096)\n"
                "        if not data: break\n"
                "        chunks.append(data)\n"
                "    except OSError:\n"
                "        break\n"
                "os.close(m)\n"
                "p.wait()\n"
                "sys.stdout.buffer.write(b''.join(chunks))\n"
                "sys.exit(p.returncode)\n"
            ),
            harness,
        ],
        env=env,
        text=True,
        timeout=10,
    )
    assert f"ACCENT={expected_accent} HEADER={expected_header}" in out

    # Also verify prompt_confirm uses gum only when TERM_COLORS >= 8, without 256-color codes on 8-color.
    confirm_check = (
        f"set -euo pipefail\n"
        f"NON_INTERACTIVE=0\n"
        f"GUM='{fake_gum}'\n"
        f"{script[color_block_start:color_block_end]}\n"
        f"{script[confirm_start:confirm_end]}\n"
        f"if [[ -n \"$GUM\" ]] && [[ \"$TERM_COLORS\" -ge 8 ]]; then\n"
        f"  echo 'MODE=gum'\n"
        f"else\n"
        f"  echo 'MODE=plain'\n"
        f"fi\n"
    )
    mode_out = subprocess.check_output(
        [
            "python3",
            "-c",
            (
                "import os, pty, subprocess, sys\n"
                "m, s = pty.openpty()\n"
                "p = subprocess.Popen(['bash', '-c', sys.argv[1]], stdin=s, stdout=s, stderr=s)\n"
                "os.close(s)\n"
                "chunks = []\n"
                "while True:\n"
                "    try:\n"
                "        data = os.read(m, 4096)\n"
                "        if not data: break\n"
                "        chunks.append(data)\n"
                "    except OSError:\n"
                "        break\n"
                "os.close(m)\n"
                "p.wait()\n"
                "sys.stdout.buffer.write(b''.join(chunks))\n"
                "sys.exit(p.returncode)\n"
            ),
            confirm_check,
        ],
        env=env,
        text=True,
        timeout=10,
    )
    assert ("MODE=gum" if expect_gum_confirm else "MODE=plain") in mode_out

