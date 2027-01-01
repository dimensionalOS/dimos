# Copyright 2026-2027 Dimensional Inc.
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

import json
import os
from pathlib import Path
import signal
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
            "import atexit, logging, os, signal, subprocess, sys, threading\n"
            "from pathlib import Path\n"
            "import psutil\n"
            "from dimos.core import process_output\n"
            "from dimos.utils.testing.waiting import wait_until\n"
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
# One small write spans two rotations without filling the socket if the writer is paused.
payload = b"a" * 1000 + b"b" * 1000 + b"after the cut"
assert os.write(1, payload) == len(payload)
os._exit(0)
""",
    )
    active = tmp_path / "stdio-x.log"
    backup = tmp_path / "stdio-x.log.1"
    wait_until(lambda: active.read_bytes() == b"after the cut", timeout=5.0)
    assert backup.read_bytes() == b"b" * 1000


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
    sys.stdout.buffer.write(b"x" * 3000)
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


def test_a_failed_rotation_is_retried_on_the_next_chunk(tmp_path: Path) -> None:
    active = tmp_path / "stdio-x.log"
    with active.open("a+b") as output:
        subprocess.run(
            [
                sys.executable,
                "-c",
                """
import os, sys
from dimos.core import process_output_writer

truncate = os.ftruncate
def fail_once(fd, size):
    os.ftruncate = truncate
    raise OSError("cannot truncate")

os.ftruncate = fail_once
process_output_writer.drain(sys.argv[1], 4)
""",
                str(active),
            ],
            input=b"prev" + b"drop" + b"last",
            stdout=output,
            check=True,
            timeout=10,
        )
    assert active.read_bytes() == b"last"
    assert (tmp_path / "stdio-x.log.1").read_bytes() == b"prev"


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


def test_exit_drains_and_reaps_the_writer(tmp_path: Path) -> None:
    _run(
        tmp_path,
        """
def check_reaped():
    # Cleanup registered before redirection may write directly to the descriptors.
    os.write(1, b"late stdout")
    os.write(2, b"late stderr")
    try:
        os.waitpid(writer.pid, os.WNOHANG)
    except ChildProcessError:
        open(os.path.join(os.environ["DIMOS_RUN_LOG_DIR"], "reaped"), "w").close()

atexit.register(check_reaped)
process_output.redirect_output("x")
writer, = psutil.Process().children()
print("last words", end="")
""",
    )
    assert (tmp_path / "reaped").exists()
    assert (tmp_path / "stdio-x.log").read_text() == "last words"


def test_exiting_a_forked_helper_keeps_the_parent_logging(tmp_path: Path) -> None:
    _run(
        tmp_path,
        """
process_output.redirect_output("x")
child = os.fork()
if child == 0:
    signal.alarm(5)
    os.write(1, b"helper output\\n")
    sys.exit(0)
assert os.waitpid(child, 0) == (child, 0)
assert os.get_blocking(1)
os.write(2, b"parent output\\n")
""",
    )
    log = (tmp_path / "stdio-x.log").read_bytes()
    assert b"helper output\n" in log
    assert log.endswith(b"parent output\n")


def test_an_early_writer_exit_is_reaped_and_reported_while_running(tmp_path: Path) -> None:
    _run(
        tmp_path,
        """
process_output.redirect_output("x")
writer, = psutil.Process().children()
with subprocess.Popen(
    [sys.executable, "-c", "import os, sys; sys.stdin.read(); os.write(2, b'child')"],
    stdin=subprocess.PIPE,
) as child:
    writer.kill()
    log = Path(os.environ["DIMOS_RUN_LOG_DIR"]) / "main.jsonl"
    wait_until(lambda: log.exists() and "Output writer exited" in log.read_text(), timeout=5)
    wait_until(lambda: not writer.is_running(), timeout=5)
    child.communicate(timeout=5)
    assert child.returncode == 0
os.write(1, b"native")
print("the worker continues", flush=True)
""",
    )
    records = (tmp_path / "main.jsonl").read_text().splitlines()
    [failure] = [json.loads(line) for line in records if "Output writer exited" in line]
    assert failure["file"] == "stdio-x.log"
    assert failure["exit_code"] == -signal.SIGKILL


def test_shutdown_leaves_a_reused_stdout_alone(tmp_path: Path) -> None:
    _run(
        tmp_path,
        """
process_output.redirect_output("x")
print("partial line", end="")
reader, sender = os.pipe()
os.set_blocking(sender, False)
try:
    while True:
        os.write(sender, b"x" * 4096)
except BlockingIOError:
    pass
os.set_blocking(sender, True)
os.dup2(sender, 1)
signal.alarm(5)
process_output.begin_shutdown()
assert not os.get_blocking(2)
assert os.get_blocking(1)
process_output.close_output()
signal.alarm(0)
assert os.path.samestat(os.fstat(1), os.fstat(sender))
os.close(reader)
os.close(sender)
""",
    )
    assert (tmp_path / "stdio-x.log").read_text() == "partial line"


def test_a_stalled_writer_does_not_block_shutdown(tmp_path: Path) -> None:
    _run(
        tmp_path,
        """
process_output.redirect_output("x")
writer, = psutil.Process().children()
writer.suspend()
rescued = threading.Event()
def rescue():
    rescued.set()
    writer.kill()
timeout = threading.Timer(10, rescue)
timeout.start()
try:
    os.waitpid(writer.pid, os.WUNTRACED)
    # Even a native write started before shutdown has to time out.
    assert os.get_blocking(2)
    while True:
        try:
            os.write(2, b"x" * 8192)
        except BlockingIOError:
            break
    process_output.begin_shutdown()
    assert not os.get_blocking(1) and not os.get_blocking(2)
    print("stopping", flush=True)
    process_output.close_output()
    assert not rescued.is_set()
    assert not writer.is_running()
finally:
    timeout.cancel()
    timeout.join()
    if writer.is_running():
        writer.kill()
        writer.wait(timeout=5)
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
