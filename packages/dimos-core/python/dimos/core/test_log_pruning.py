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

from contextlib import closing
import os
from pathlib import Path
import sqlite3
import subprocess
import sys
import time

from filelock import FileLock
import pytest
from pytest_mock import MockerFixture

from dimos.constants import LOOSE_LOG_MAX_AGE, RUN_LOG_MAX_AGE
from dimos.core import log_pruning, run_registry
from dimos.core.coordination.process_lifecycle import process_identity
from dimos.core.log_pruning import prune_logs

DAY = 24 * 3600.0
OLD_RUN = RUN_LOG_MAX_AGE + DAY
OLD_FILE = LOOSE_LOG_MAX_AGE + DAY
# No process has it: it is above the largest PID that Linux and macOS give.
DEAD_PID = 2**22 + 1


@pytest.fixture(autouse=True)
def registry(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setattr(run_registry, "REGISTRY_DIR", tmp_path / "runs")


@pytest.fixture
def logs(tmp_path: Path) -> Path:
    folder = tmp_path / "logs"
    folder.mkdir()
    return folder


def _age(path: Path, seconds: float) -> None:
    then = time.time() - seconds
    os.utime(path, (then, then))


def _run_folder(logs: Path, run_id: str, *, age: float, size: int = 10) -> Path:
    folder = logs / run_id
    folder.mkdir()
    (folder / "main.jsonl").write_bytes(b"x" * size)
    _age(folder / "main.jsonl", age)
    _age(folder, age)
    return folder


def _loose_file(logs: Path, name: str, *, age: float) -> Path:
    path = logs / name
    path.write_bytes(b"x" * 10)
    _age(path, age)
    return path


def _names(logs: Path) -> set[str]:
    return {path.name for path in logs.iterdir()} - {".prune.lock"}


def test_old_run_folders_and_old_loose_files_go(logs: Path, mocker: MockerFixture) -> None:
    _run_folder(logs, "20260101-000000-aaaa-old", age=OLD_RUN)
    _run_folder(logs, "20260102-000000-bbbb-young", age=DAY)
    _loose_file(logs, f"dimos_20260101_000000_{DEAD_PID}.jsonl", age=OLD_FILE)
    _loose_file(logs, f"dimos_20260101_000000_{DEAD_PID}.jsonl.3", age=OLD_FILE)
    _loose_file(logs, f"dimos_20260102_000000_{DEAD_PID}.jsonl", age=DAY)
    info = mocker.patch.object(log_pruning.logger, "info")

    prune_logs(logs)

    assert _names(logs) == {
        "20260102-000000-bbbb-young",
        f"dimos_20260102_000000_{DEAD_PID}.jsonl",
    }
    info.assert_called_once_with("Pruned old logs", folders=1, files=2, bytes=30)


def test_nothing_is_logged_when_nothing_goes(logs: Path, mocker: MockerFixture) -> None:
    _run_folder(logs, "20260102-000000-bbbb-young", age=DAY)
    info = mocker.patch.object(log_pruning.logger, "info")

    prune_logs(logs)

    info.assert_not_called()


def test_a_run_folder_is_as_old_as_its_newest_file(logs: Path) -> None:
    folder = _run_folder(logs, "20260101-000000-aaaa-long", age=OLD_RUN)
    (folder / "stdio-worker-1.log").write_text("still printing")
    # Writing to a file that exists does not change the time of its folder.
    _age(folder, OLD_RUN)

    prune_logs(logs)

    assert folder.exists()


def test_an_extensionless_mcap_recording_is_preserved(logs: Path) -> None:
    folder = _run_folder(logs, "20260101-000000-aaaa-recorded", age=OLD_RUN)
    recording = folder / "session"
    recording.write_bytes(b"\x89MCAP0\r\n" + bytes(64))
    _age(recording, OLD_RUN)
    _age(folder, OLD_RUN)

    prune_logs(logs)

    assert recording.is_file()


@pytest.mark.parametrize("filename", ["recording.sqlite", "observations"])
def test_a_sqlite_recording_can_have_any_filename(logs: Path, filename: str) -> None:
    recorded = _run_folder(logs, "20260101-000000-aaaa-recorded", age=OLD_RUN)
    with closing(sqlite3.connect(recorded / filename)) as database:
        database.execute("CREATE TABLE observations (value TEXT)")
    _age(recorded / filename, OLD_RUN)
    _age(recorded, OLD_RUN)

    prune_logs(logs)

    assert (recorded / filename).is_file()


@pytest.mark.parametrize(
    "recording, age",
    [
        ("memory.mcap", OLD_RUN),
        ("memory-123456.mcap", DAY),
        ("memory.db", OLD_RUN),
        ("rerun.rrd", OLD_RUN),
    ],
)
def test_recordings_in_the_log_folder_are_preserved_and_do_not_count_toward_the_limit(
    logs: Path, monkeypatch: pytest.MonkeyPatch, recording: str, age: float
) -> None:
    monkeypatch.setattr(log_pruning, "RUN_LOGS_MAX_BYTES", 50)
    recorded = _run_folder(logs, "20260101-000000-aaaa-recorded", age=age)
    (recorded / recording).write_bytes(b"x" * 100)
    _age(recorded / recording, age)
    _age(recorded, age)
    _run_folder(logs, "20260102-000000-bbbb-expired", age=OLD_RUN)
    recent = _run_folder(logs, "20260103-000000-cccc-recent", age=2 * DAY)

    prune_logs(logs)

    assert (recorded / recording).read_bytes() == b"x" * 100
    assert _names(logs) == {recorded.name, recent.name}


def test_over_the_size_limit_the_oldest_go_first(
    logs: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(log_pruning, "RUN_LOGS_MAX_BYTES", 250)
    _run_folder(logs, "20260103-000000-cccc-newest", age=DAY, size=100)
    _run_folder(logs, "20260101-000000-aaaa-oldest", age=3 * DAY, size=100)
    _run_folder(logs, "20260102-000000-bbbb-middle", age=2 * DAY, size=100)

    prune_logs(logs)

    assert _names(logs) == {"20260103-000000-cccc-newest", "20260102-000000-bbbb-middle"}


def test_a_folder_that_changed_in_the_last_hour_stays_over_the_size_limit(
    logs: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    """Its run may be starting, with no watchdog and no registry entry yet."""
    monkeypatch.setattr(log_pruning, "RUN_LOGS_MAX_BYTES", 50)
    _run_folder(logs, "20260101-000000-aaaa-stopped", age=DAY, size=100)
    _run_folder(logs, "20260102-000000-bbbb-starting", age=60, size=100)

    prune_logs(logs)

    assert _names(logs) == {"20260102-000000-bbbb-starting"}


def test_a_folder_that_cannot_be_deleted_is_not_counted(
    logs: Path, monkeypatch: pytest.MonkeyPatch, mocker: MockerFixture
) -> None:
    monkeypatch.setattr(log_pruning, "RUN_LOGS_MAX_BYTES", 150)
    stuck = _run_folder(logs, "20260101-000000-aaaa-of-root", age=3 * DAY, size=100)
    _run_folder(logs, "20260102-000000-bbbb-middle", age=2 * DAY, size=100)
    _run_folder(logs, "20260103-000000-cccc-newest", age=DAY, size=100)
    rmtree = log_pruning.shutil.rmtree

    def refuse_the_stuck_one(path: Path) -> None:
        if path == stuck:
            raise PermissionError(path)
        rmtree(path)

    mocker.patch.object(log_pruning.shutil, "rmtree", side_effect=refuse_the_stuck_one)
    info = mocker.patch.object(log_pruning.logger, "info")

    prune_logs(logs)

    assert _names(logs) == {stuck.name, "20260103-000000-cccc-newest"}
    info.assert_called_once_with("Pruned old logs", folders=1, files=0, bytes=100)


def test_a_pass_does_nothing_while_another_one_is_at_work(logs: Path) -> None:
    old = _run_folder(logs, "20260101-000000-aaaa-old", age=OLD_RUN)

    with FileLock(logs / ".prune.lock"):
        prune_logs(logs)
        assert old.exists()

    prune_logs(logs)
    assert not old.exists()


def test_the_folder_of_a_live_run_in_the_registry_stays(
    logs: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(log_pruning, "RUN_LOGS_MAX_BYTES", 50)
    live = _run_folder(logs, "20260101-000000-aaaa-live", age=OLD_RUN, size=100)
    dead = _run_folder(logs, "20260101-000000-bbbb-dead", age=OLD_RUN)
    young = _run_folder(logs, "20260102-000000-cccc-young", age=DAY)
    run_registry.RunEntry(
        live.name, os.getpid(), "live", "now", str(live), pid_identity=process_identity(os.getpid())
    ).save()
    run_registry.RunEntry(dead.name, DEAD_PID, "dead", "now", str(dead)).save()

    prune_logs(logs)

    # The live folder is over the limit alone, and that deletes no other folder.
    assert _names(logs) == {live.name, young.name}


def test_the_folder_that_a_process_logs_to_stays(logs: Path) -> None:
    """A fragment of a hosted run is not in the registry of its machine."""
    used = _run_folder(logs, "20260101-000000-aaaa-fragment", age=OLD_RUN)
    with subprocess.Popen(
        [sys.executable, "-c", "import sys; print('ready', flush=True); sys.stdin.read()"],
        env=os.environ | {"DIMOS_RUN_LOG_DIR": str(used)},
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
    ) as worker:
        assert worker.stdout is not None
        assert worker.stdout.readline() == b"ready\n"
        prune_logs(logs)

    assert used.exists()


def test_the_file_of_a_live_process_stays(logs: Path) -> None:
    mine = _loose_file(logs, f"dimos_20260101_000000_{os.getpid()}.jsonl", age=OLD_FILE)

    prune_logs(logs)

    assert mine.exists()


def test_what_is_not_a_log_stays(logs: Path) -> None:
    _run_folder(logs, "typesafe", age=OLD_RUN)
    _loose_file(logs, "notes.jsonl", age=OLD_FILE)
    target = _run_folder(logs.parent, "20260101-000000-aaaa-elsewhere", age=OLD_RUN)
    (logs / "20260101-000000-bbbb-link").symlink_to(target, target_is_directory=True)

    prune_logs(logs)

    assert _names(logs) == {"typesafe", "notes.jsonl", "20260101-000000-bbbb-link"}
    assert target.exists()


def test_a_timestamped_directory_without_a_run_log_is_preserved(logs: Path) -> None:
    folder = logs / "20260101-120000-calibration"
    folder.mkdir()
    poses = folder / "main.jsonl.csv"
    poses.write_text("x,y")
    _age(poses, OLD_RUN)
    _age(folder, OLD_RUN)
    prune_logs(logs)
    assert poses.read_text() == "x,y"


def test_an_interrupted_rotation_leaves_a_prunable_run(logs: Path) -> None:
    folder = _run_folder(logs, "20260101-000000-aaaa-rotated", age=OLD_RUN)
    (folder / "main.jsonl").rename(folder / "main.jsonl.1")
    _age(folder, OLD_RUN)

    prune_logs(logs)

    assert not folder.exists()
