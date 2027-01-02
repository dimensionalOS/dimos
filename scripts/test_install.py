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


def _run_bash_in_pty(bash_script: str, env: dict[str, str]) -> str:
    pty_runner = (
        "import os, pty, subprocess, sys\n"
        "master_fd, slave_fd = pty.openpty()\n"
        "proc = subprocess.Popen(['bash', '-c', sys.argv[1]], stdin=slave_fd, stdout=slave_fd, stderr=slave_fd)\n"
        "os.close(slave_fd)\n"
        "chunks = []\n"
        "while True:\n"
        "    try:\n"
        "        data = os.read(master_fd, 4096)\n"
        "        if not data:\n"
        "            break\n"
        "        chunks.append(data)\n"
        "    except OSError:\n"
        "        break\n"
        "os.close(master_fd)\n"
        "proc.wait()\n"
        "sys.stdout.buffer.write(b''.join(chunks))\n"
        "sys.exit(proc.returncode)\n"
    )
    return subprocess.check_output(
        ["python3", "-c", pty_runner, bash_script],
        env=env,
        text=True,
        timeout=10,
    )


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

    script = install_sh.read_text()
    color_block_start = script.index("_detected_colors=0")
    color_block_end = script.index("info()  {", color_block_start)
    confirm_start = script.index("prompt_confirm() {")
    confirm_end = script.index("# ─── ascii banner", confirm_start)
    harness = (
        f"set -euo pipefail\n"
        f"NON_INTERACTIVE=0\n"
        f"GUM='{fake_gum}'\n"
        f"{script[color_block_start:color_block_end]}\n"
        f"{script[confirm_start:confirm_end]}\n"
        f"printf 'ACCENT=%s HEADER=%s PROMPT_COLORS=%s\\n' \"$GUM_ACCENT\" \"$GUM_HEADER\" \"$PROMPT_COLORS\"\n"
        f"if [[ -n \"$GUM\" ]] && [[ \"$PROMPT_COLORS\" -ge 8 ]]; then\n"
        f"  echo 'MODE=gum'\n"
        f"else\n"
        f"  echo 'MODE=plain'\n"
        f"fi\n"
    )

    env = {"PATH": f"{fake_bin}:/usr/bin:/bin", "TERM": "xterm"}
    if no_color is not None:
        env["NO_COLOR"] = no_color

    output = _run_bash_in_pty(harness, env)
    assert f"ACCENT={expected_accent} HEADER={expected_header}" in output
    assert ("MODE=gum" if expect_gum_confirm else "MODE=plain") in output


def test_installer_piped_stdout_keeps_prompt_colors(tmp_path: Path) -> None:
    install_sh = Path(__file__).with_name("install.sh")
    fake_bin = tmp_path / "bin"
    fake_bin.mkdir()

    fake_tput = fake_bin / "tput"
    fake_tput.write_text("#!/bin/bash\nprintf '256\\n'\n")
    fake_tput.chmod(0o755)

    script = install_sh.read_text()
    color_block_start = script.index("_detected_colors=0")
    color_block_end = script.index("info()  {", color_block_start)
    # Pipe stdout through cat (simulating `install.sh | tee install.log`) inside a PTY so stderr stays a TTY.
    probe_script = tmp_path / "probe_piped.sh"
    probe_script.write_text(
        f"set -euo pipefail\n"
        f"{script[color_block_start:color_block_end]}\n"
        f'printf "STDOUT_COLORS=%s PROMPT_COLORS=%s CYAN=%s ACCENT=%s\\n" '
        f'"$STDOUT_COLORS" "$PROMPT_COLORS" "$CYAN" "$GUM_ACCENT"\n'
    )
    harness = f"set -euo pipefail\nbash '{probe_script}' | cat\n"

    env = {"PATH": f"{fake_bin}:/usr/bin:/bin", "TERM": "xterm-256color"}
    output = _run_bash_in_pty(harness, env)
    assert "STDOUT_COLORS=0 PROMPT_COLORS=256 CYAN= ACCENT=44" in output


