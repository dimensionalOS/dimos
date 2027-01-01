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

import runpy
import sys

import pytest


def test_entry_module_runs_the_cli(
    monkeypatch: pytest.MonkeyPatch, capsys: pytest.CaptureFixture[str]
) -> None:
    monkeypatch.setattr(sys, "argv", ["dimos", "--help"])
    # runpy warns when the module it runs as __main__ is already imported.
    monkeypatch.delitem(sys.modules, "dimos.cli.entry", raising=False)

    with pytest.raises(SystemExit) as exited:
        runpy.run_module("dimos.cli.entry", run_name="__main__")

    assert exited.value.code == 0
    assert "Dimensional CLI" in capsys.readouterr().out
