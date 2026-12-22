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

import pytest
import typer

from dimos.cli.commands.lifecycle import log_cmd
from dimos.core import log_viewer, run_registry
from experimental.gateway import logs

SELECTED = "20260101-110000-old"
SIBLING = "20260101-120000-new"


@pytest.fixture(params=["run directory", "main.jsonl"])
def redirect_log(tmp_path, monkeypatch, request):
    root = tmp_path / "logs"
    monkeypatch.setattr(run_registry, "REGISTRY_DIR", tmp_path / "runs")
    monkeypatch.setattr(log_viewer, "LOG_DIR", root)
    monkeypatch.setattr(logs, "LOG_DIR", root)
    selected, sibling = root / SELECTED, root / SIBLING
    if request.param == "main.jsonl":
        selected = tmp_path / "custom-log-directory"
        run_registry.RunEntry(SELECTED, 123, "old", "2026-01-01T11:00:00Z", str(selected)).save()
    for folder, event in [(selected, "old"), (sibling, "new")]:
        folder.mkdir(parents=True)
        (folder / "main.jsonl").write_text(f'{{"event":"{event}"}}\n')

    def redirect():
        source, target = selected, sibling
        if request.param == "main.jsonl":
            source, target = source / "main.jsonl", target / "main.jsonl"
        source.rename(source.with_suffix(".saved"))
        source.symlink_to(target)

    return redirect


def test_cli_explicit_run_log(redirect_log, capsys):
    def show(run_id):
        log_cmd(run_id=run_id, follow=False, lines=10, all_lines=False, json_output=True)

    show(SELECTED)
    assert capsys.readouterr().out == '{"event":"old"}\n'
    path = log_viewer.resolve_log_path(SELECTED)
    assert path is not None
    redirect_log()
    with pytest.raises(OSError):
        log_viewer.read_log(path)
    with pytest.raises(OSError):
        log_viewer.read_log(path, count=None)
    with pytest.raises(OSError):
        next(log_viewer.follow_log(path))
    with pytest.raises(typer.Exit):
        show(SELECTED)
    assert "No log files found" in capsys.readouterr().err
    show(SIBLING)
    assert capsys.readouterr().out == '{"event":"new"}\n'


def test_gateway_explicit_run_log(tmp_path, redirect_log):
    found = logs.find(tmp_path, SELECTED)
    assert found is not None
    run_id, file = found
    assert run_id == SELECTED
    assert [record["event"] for record in logs.read(file, run_id, None, 10)["records"]] == ["old"]
    redirect_log()
    assert logs.read(file, run_id, None, 10)["records"] == []
    assert logs.find(tmp_path, SELECTED) is None
    assert logs.find(tmp_path, SIBLING) is not None


def test_stopped_run_id_cannot_name_a_path(tmp_path, monkeypatch):
    monkeypatch.setattr(run_registry, "REGISTRY_DIR", tmp_path / "runs")
    monkeypatch.setattr(log_viewer, "LOG_DIR", tmp_path / "logs")
    sibling = log_viewer.LOG_DIR / SIBLING
    sibling.mkdir(parents=True)
    (sibling / "main.jsonl").write_text('{"event":"new"}\n')
    assert log_viewer.resolve_log_path(f"../logs/{SIBLING}") is None
