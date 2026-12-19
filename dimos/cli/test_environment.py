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

import pytest

from dimos.cli import environment
from dimos.hosted.config import HostConfig


def test_load_cli_dotenv_works_when_the_working_directory_is_gone(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    # A terminal left in a removed worktree must still run `dimos status` and `dimos stop`.
    gone = tmp_path / "gone"
    gone.mkdir()
    monkeypatch.chdir(gone)
    gone.rmdir()
    monkeypatch.setattr(environment, "IS_CHECKOUT", False)
    monkeypatch.setattr(os, "environ", {})

    environment.load_cli_dotenv()

    assert os.environ == {}


def test_load_cli_dotenv_keeps_dotenv_host_values_out_of_host_config(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    checkout, workdir, connect = tmp_path / "checkout", tmp_path / "workdir", "tcp/10.0.0.1:7447"
    checkout.mkdir()
    workdir.mkdir()
    (checkout / ".env").write_text("HOST__NAME=checkout-host\nSHARED=from-checkout\n")
    (workdir / ".env").write_text("host__name=workdir-host\nHOST__TAGS=workdir-tags\nSHARED=cwd\n")
    (private := tmp_path / "host.env").write_text("HOST__NAME=private-host\n")
    monkeypatch.chdir(workdir)
    monkeypatch.setattr(environment, "IS_CHECKOUT", True)
    monkeypatch.setattr(environment, "DIMOS_PROJECT_ROOT", checkout)
    monkeypatch.setattr(os, "environ", {"HOST__CONNECT": connect})

    environment.load_cli_dotenv()

    assert os.environ["SHARED"] == "from-checkout"
    pkg, repo = HostConfig(_env_file=private), HostConfig(_env_file=checkout / ".env")
    assert (pkg.name, pkg.tags, pkg.connect) == ("private-host", "", connect)
    assert (repo.name, repo.tags, repo.connect) == ("checkout-host", "", connect)
