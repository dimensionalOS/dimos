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

from contextlib import closing
import os
from threading import Event

import pytest

from dimos.core import log_viewer, run_registry
from dimos.core.log_viewer import follow_log, read_log, resolve_log_path
from dimos.core.run_registry import RunEntry


@pytest.mark.parametrize(
    ("count", "history"),
    [(None, ["one\n", "two\n", "three\n"]), (2, ["two\n", "three\n"]), (0, [])],
)
def test_follow_shows_requested_history_then_appended_lines(tmp_path, count, history, mocker):
    path = tmp_path / "main.jsonl"
    path.write_text("one\ntwo\nthree\n")
    stopped = Event()

    def append_line(_delay):
        with path.open("a") as stream:
            stream.write("four\n")

    mocker.patch("dimos.core.log_viewer.time.sleep", side_effect=append_line)

    with closing(follow_log(path, stop=stopped.is_set, count=count)) as lines:
        assert [next(lines) for _ in history] == history
        assert next(lines) == "four\n"
        stopped.set()
        assert list(lines) == []


@pytest.mark.parametrize("count", [None, 3])
def test_follow_can_stop_during_history_replay(tmp_path, count):
    path = tmp_path / "main.jsonl"
    path.write_text("one\ntwo\nthree\n")
    stopped = Event()

    with closing(follow_log(path, stop=stopped.is_set, count=count)) as lines:
        assert next(lines) == "one\n"
        stopped.set()
        assert list(lines) == []


@pytest.mark.parametrize("count", [None, 3, 0])
def test_follow_can_stop_while_reading_history(tmp_path, count, mocker):
    stopped = Event()

    def read_lines():
        yield "one\n"
        stopped.set()
        yield "two\n"
        pytest.fail("Reading history continued after cancellation")

    open_log = mocker.mock_open()
    open_log.return_value.__iter__.side_effect = read_lines
    mocker.patch("builtins.open", open_log)

    assert list(follow_log(tmp_path / "main.jsonl", stop=stopped.is_set, count=count)) == []


def test_resolve_log_path_guards_symlinks_traversal_and_missing_root(tmp_path, monkeypatch):
    def write_log(directory, event):
        directory.mkdir(parents=True, exist_ok=True)
        (directory / "main.jsonl").write_text(f'{{"event": "{event}"}}\n')

    real_logs, logs_link = tmp_path / "real_logs", tmp_path / "logs_link"
    real_logs.mkdir()
    logs_link.symlink_to(real_logs)
    monkeypatch.setattr(log_viewer, "LOG_DIR", logs_link)
    monkeypatch.setattr(run_registry, "REGISTRY_DIR", tmp_path / "runs")

    run_a = "20260901-120000-a1b2-unitree-go2"
    write_log(real_logs / run_a, "ok")
    outside = tmp_path / "outside"
    write_log(outside, "outside")
    (real_logs / "99999999-100000-symd").symlink_to(outside)
    (real_logs / "99999999-100001-symf").mkdir()
    (real_logs / "99999999-100001-symf" / "main.jsonl").symlink_to(outside / "main.jsonl")

    assert resolve_log_path(run_a) == logs_link / run_a / "main.jsonl"
    assert resolve_log_path() == logs_link / run_a / "main.jsonl"
    for bad in (
        "../outside",
        f"{run_a}/../{run_a}",
        "bad\x00id",
        "99999999-100000-symd",
        "99999999-100001-symf",
    ):
        assert resolve_log_path(bad) is None, bad

    custom_dir = tmp_path / "custom-logs"
    write_log(custom_dir, "custom")
    RunEntry(
        "20260901-120500-custom", os.getpid(), "demo", "2026-09-01T12:05:00Z", str(custom_dir)
    ).save()
    assert resolve_log_path("20260901-120500-custom") == custom_dir / "main.jsonl"
    assert resolve_log_path() == custom_dir / "main.jsonl"

    write_log(real_logs / "20260901-121000-regsym", "fallback")
    RunEntry(
        "20260901-121000-regsym",
        os.getpid(),
        "demo",
        "2026-09-01T12:10:00Z",
        str(real_logs / "99999999-100001-symf"),
        domain_id="sym",
    ).save()
    assert resolve_log_path("20260901-121000-regsym") is None
    assert resolve_log_path(domain_id="sym") is None
    assert resolve_log_path(domain_id="other") == logs_link / run_a / "main.jsonl"

    monkeypatch.setattr(log_viewer, "LOG_DIR", tmp_path / "absent_logs")
    monkeypatch.setattr(run_registry, "REGISTRY_DIR", tmp_path / "absent_runs")
    assert resolve_log_path(run_a) is None
    assert resolve_log_path() is None


def test_resolve_log_path_excludes_other_domain_symlinked_folder(tmp_path, monkeypatch):
    logs_dir = tmp_path / "logs"
    monkeypatch.setattr(log_viewer, "LOG_DIR", logs_dir)
    monkeypatch.setattr(run_registry, "REGISTRY_DIR", tmp_path / "runs")
    older, newer = logs_dir / "20260901-110000-older", logs_dir / "20260901-120000-newer"
    for directory, event in ((older, "older"), (newer, "newer")):
        directory.mkdir(parents=True)
        (directory / "main.jsonl").write_text(f'{{"event": "{event}"}}\n')
    alias = tmp_path / "live-alias"
    alias.symlink_to(newer)
    RunEntry(
        "20260901-120000-alias",
        os.getpid(),
        "demo",
        "2026-09-01T12:00:00Z",
        str(alias),
        domain_id="other",
    ).save()
    assert resolve_log_path(domain_id="mine") == older / "main.jsonl"


@pytest.mark.parametrize("swap", ["folder", "file"])
def test_read_and_follow_reject_swapped_symlink(tmp_path, monkeypatch, swap):
    logs_dir = tmp_path / "logs"
    monkeypatch.setattr(log_viewer, "LOG_DIR", logs_dir)
    monkeypatch.setattr(run_registry, "REGISTRY_DIR", tmp_path / "runs")
    run_id = "20260901-120000-target"
    run_dir, other_dir = logs_dir / run_id, logs_dir / "20260901-110000-other"
    for directory, event in ((run_dir, "target"), (other_dir, "other")):
        directory.mkdir(parents=True)
        (directory / "main.jsonl").write_text(f'{{"event": "{event}"}}\n')
    path = resolve_log_path(run_id)
    assert path == run_dir / "main.jsonl"
    if swap == "folder":
        run_dir.rename(tmp_path / "moved-target")
        run_dir.symlink_to(other_dir)
    else:
        path.unlink()
        path.symlink_to(other_dir / "main.jsonl")
    with pytest.raises(OSError):
        read_log(path)
    with pytest.raises(OSError):
        read_log(path, None)
    with pytest.raises(OSError), closing(follow_log(path)) as lines:
        next(lines)
