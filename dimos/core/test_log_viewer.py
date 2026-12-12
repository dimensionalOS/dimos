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
from threading import Event

import pytest

from dimos.core.log_viewer import follow_log, read_log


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


@pytest.mark.parametrize("count", [None, 3])
def test_log_history_spans_rotated_files(tmp_path, count, mocker):
    path = tmp_path / "main.jsonl"
    records = [f"{i}\n" for i in range(12)]
    for i, line in enumerate(reversed(records)):
        (tmp_path / (f"main.jsonl.{i}" if i else "main.jsonl")).write_text(line)
    mocker.patch("dimos.core.log_viewer.time.sleep", side_effect=AssertionError("Missing history"))
    expected = records if count is None else records[-count:]
    assert read_log(path, count) == expected
    with closing(follow_log(path, count=count)) as lines:
        assert [next(lines) for _ in expected] == expected


def test_follow_resumes_after_rotation(tmp_path, mocker):
    path = tmp_path / "main.jsonl"
    path.write_text("one\n")

    stat = type(path).stat

    def rotate(file):
        mocker.stop(check)
        # One more append after the follower saw EOF, then two rotations.
        with path.open("a") as stream:
            stream.write("two\n")
        path.rename(tmp_path / "main.jsonl.2")
        (tmp_path / "main.jsonl.1").write_text("three\n")
        path.write_text("four\n")
        return stat(file)

    mocker.patch("dimos.core.log_viewer.time.sleep", side_effect=AssertionError("Missing record"))
    with closing(follow_log(path, count=1)) as lines:
        assert next(lines) == "one\n"
        check = mocker.patch.object(type(path), "stat", autospec=True, side_effect=rotate)
        assert [next(lines) for _ in range(3)] == ["two\n", "three\n", "four\n"]


@pytest.mark.parametrize("rotate_before", [1, 2])
@pytest.mark.parametrize("rotations", [1, 2])
def test_rotation_during_history_reads_each_file_once(tmp_path, mocker, rotate_before, rotations):
    path = tmp_path / "main.jsonl"
    first = tmp_path / "main.jsonl.1"
    second = tmp_path / "main.jsonl.2"
    path.write_text("same\n")
    first.write_text("same\n")
    second.write_text("oldest\n")

    def open_log(name):
        if str(name) == f"{path}.{rotate_before}":
            for i in range(rotations):
                for j in range(2 + i, 0, -1):
                    (tmp_path / f"main.jsonl.{j}").rename(tmp_path / f"main.jsonl.{j + 1}")
                path.rename(first)
                path.write_text("next\n")
        return open(name)

    mocker.patch("dimos.core.log_viewer.open", side_effect=open_log, create=True)
    assert read_log(path, count=None) == ["oldest\n", "same\n", "same\n"]
