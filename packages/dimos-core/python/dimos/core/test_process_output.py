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
import subprocess
import sys

import pytest

from dimos.utils.testing.waiting import wait_until


def _run(folder: Path, code: str) -> None:
    # The redirect affects the entire interpreter.
    result = subprocess.run(
        [
            sys.executable,
            "-c",
            "import logging, os, subprocess, sys, threading, time\n"
            "from dimos.core import process_output\n"
            "from dimos.utils.logging_config import setup_logger\n" + code,
        ],
        env=os.environ | {"DIMOS_RUN_LOG_DIR": str(folder), "DIMOS_LOG_LEVEL": "INFO"},
        capture_output=True,
        text=True,
        timeout=60,
    )
    assert (result.returncode, result.stdout, result.stderr) == (0, "", "")


def test_output_of_python_native_code_and_children_is_in_the_file(tmp_path: Path) -> None:
    _run(
        tmp_path,
        """
process_output.redirect_output("x")
print("printed")
print("to stderr", file=sys.stderr)
os.write(2, b"native\\n")
subprocess.run([sys.executable, "-c", "print('child')"], check=True)
print("last words")
os._exit(0)
""",
    )
    path = tmp_path / "stdio-x.log"
    wait_until(lambda: path.read_text().endswith("last words\n"), timeout=5.0)
    assert path.read_text().splitlines() == [
        "printed",
        "to stderr",
        "native",
        "child",
        "last words",
    ]


def test_only_records_that_are_not_in_the_log_file_are_printed(tmp_path: Path) -> None:
    _run(
        tmp_path,
        """
earlier = setup_logger()
logging.getLogger("a_library").addHandler(logging.StreamHandler())
process_output.redirect_output("x")
earlier.info("from an earlier logger")
setup_logger().info("from a later logger")
logging.getLogger("a_library").warning("from a library")
""",
    )
    log = (tmp_path / "main.jsonl").read_text()
    assert "from an earlier logger" in log
    assert "from a later logger" in log
    path = tmp_path / "stdio-x.log"
    wait_until(lambda: path.read_text() == "from a library\n", timeout=5.0)


def test_the_file_is_bounded_and_the_newest_output_is_kept(tmp_path: Path) -> None:
    _run(
        tmp_path,
        """
process_output.OUTPUT_LIMIT = 1000
process_output.redirect_output("x")
for line_number in range(1000):
    print(f"line {line_number}")
print("after the cut")
os._exit(0)
""",
    )
    active = tmp_path / "stdio-x.log"
    backup = tmp_path / "stdio-x.log.1"
    wait_until(lambda: active.read_bytes().endswith(b"after the cut\n"), timeout=5.0)
    assert active.stat().st_size <= 1000
    assert backup.stat().st_size <= 1000
    output = "".join(f"line {line_number}\n" for line_number in range(1000)) + "after the cut\n"
    assert (backup.read_text() + active.read_text())[-1000:] == output[-1000:]


def test_an_inherited_descriptor_keeps_writing_across_rotations(tmp_path: Path) -> None:
    _run(
        tmp_path,
        """
process_output.OUTPUT_LIMIT = 1000
process_output.redirect_output("x")
with subprocess.Popen(
    [sys.executable, "-c", "import os, sys; sys.stdin.read(); os.write(2, b'child')"],
    stdin=subprocess.PIPE,
) as child:
    sys.stdout.buffer.write(b"x" * 100_000)
    sys.stdout.flush()
    child.communicate(timeout=10)
    assert child.returncode == 0
os.write(2, b"parent")
""",
    )
    active = tmp_path / "stdio-x.log"
    backup = tmp_path / "stdio-x.log.1"
    wait_until(lambda: active.read_bytes().endswith(b"parent"), timeout=5.0)
    assert backup.read_bytes() == b"x" * 1000
    assert active.read_bytes() == b"childparent"


@pytest.mark.skipif(not Path("/dev/full").exists(), reason="needs /dev/full")
def test_print_does_not_raise_on_a_full_disk(tmp_path: Path) -> None:
    (tmp_path / "stdio-x.log").symlink_to("/dev/full")
    _run(
        tmp_path,
        """
process_output.redirect_output("x")
print("lost")
print("lost too", file=sys.stderr, flush=True)
""",
    )


def test_a_second_redirect_does_nothing(tmp_path: Path) -> None:
    _run(
        tmp_path,
        """
process_output.redirect_output("x")
stdout, threads = sys.stdout, threading.active_count()
process_output.redirect_output("x")
assert (sys.stdout, threading.active_count()) == (stdout, threads)
""",
    )


def test_output_that_the_terminal_no_longer_takes_does_not_stop_the_redirect(
    tmp_path: Path,
) -> None:
    _run(
        tmp_path,
        """
class HungUp:
    def flush(self):
        raise OSError(5, "Input/output error")

sys.stdout = sys.stderr = HungUp()
process_output.redirect_output("x")
print("printed")
""",
    )
    path = tmp_path / "stdio-x.log"
    wait_until(lambda: path.read_text() == "printed\n", timeout=5.0)


def test_without_a_file_the_output_is_thrown_away_on_request(tmp_path: Path) -> None:
    (tmp_path / "stdio-x.log").mkdir()
    _run(
        tmp_path,
        """
try:
    process_output.redirect_output("x")
except IsADirectoryError:
    pass
else:
    raise AssertionError("redirected to a folder")
assert not process_output.is_redirected()
process_output.redirect_output("x", or_devnull=True)
assert process_output.is_redirected()
print("lost")
print("lost too", file=sys.stderr, flush=True)
assert os.path.samestat(os.fstat(1), os.stat(os.devnull))
""",
    )
