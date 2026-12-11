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

"""Git inspection must not fork a multithreaded macOS gateway."""

import os
import sys

import pytest

from experimental.gateway import store


def test_git_output_and_failure(tmp_path):
    assert store.git(tmp_path, "--version").startswith("git version ")
    assert store.git(tmp_path, "--not-a-git-option") is None


def test_missing_git_is_reported_as_unavailable(tmp_path, monkeypatch):
    monkeypatch.setattr(store.shutil, "which", lambda _: None)
    assert store.git(tmp_path, "--version") is None


@pytest.mark.skipif(sys.platform != "darwin", reason="macOS fork/dyld lock regression")
def test_git_inspection_uses_os_spawn_without_parent_fork(tmp_path, mocker):
    # Observe the actual OS entry point, not just Popen options. Python's
    # register_at_fork hooks do not cover subprocess's C fork path.
    spawn = mocker.spy(os, "posix_spawn")
    answer = store.git(tmp_path, "--version")
    assert answer.startswith("git version ")
    spawn.assert_called_once()
