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
from typing import Any

import pytest
from pytest_mock import MockerFixture
import typer
from typer.testing import CliRunner

from dimos.cli.commands import lifecycle as cli
from dimos.cli.dimos import main
from dimos.core.packages import MissingPackageError, install_command


@pytest.fixture
def config_dir(monkeypatch: pytest.MonkeyPatch, tmp_path: Path) -> Path:
    config_dir = tmp_path / "dimos"
    monkeypatch.setattr(cli, "CONFIG_DIR", config_dir)
    return config_dir


def test_legacy_flat_file_is_refused_with_instructions(
    config_dir: Path, capsys: pytest.CaptureFixture[str]
) -> None:
    config_dir.write_text('{"viewer": "rerun"}')
    with pytest.raises(typer.Exit):
        cli._reject_legacy_config()
    assert "mv " in capsys.readouterr().err
    assert config_dir.read_text() == '{"viewer": "rerun"}'


def test_no_legacy_file_passes(config_dir: Path) -> None:
    cli._reject_legacy_config()  # nothing exists

    config_dir.mkdir()  # already a directory
    cli._reject_legacy_config()


@pytest.mark.parametrize(
    ("run_args", "file_config", "expected_exit", "expected_speed"),
    [
        (["replay", "--replay.speed", "inf"], {}, 2, None),
        (["replay", "memory-module", "--speed=inf"], {}, 2, None),
        (["replay", "memory-module", "--speed", "0.375"], {"replay": {"speed": 0}}, 0, 0.375),
    ],
)
def test_bad_replay_speed_precedes_recording_discovery(
    monkeypatch: pytest.MonkeyPatch,
    tmp_path: Path,
    run_args: list[str],
    file_config: dict[str, object],
    expected_exit: int,
    expected_speed: float | None,
) -> None:
    import json
    from unittest.mock import patch

    from dimos.core.global_config import global_config
    from dimos.memory import replay_module
    from dimos.memory.store.sqlite import SqliteStore
    from dimos.msgs.std_msgs.String import String

    recording = tmp_path / "go2_short.db"
    with SqliteStore(path=str(recording)) as store:
        store.stream("words", String).append(String("hello"), ts=1.0)
    env_recording = tmp_path / "env.db"
    with SqliteStore(path=str(env_recording)) as store:
        store.stream("other", String).append(String("wrong"), ts=1.0)
    config_file = tmp_path / "config.json"
    config_file.write_text(json.dumps(file_config))

    saved_globals = global_config.model_dump()
    saved_fields_set = set(global_config.model_fields_set)
    monkeypatch.chdir(tmp_path)
    monkeypatch.setenv("REPLAY_DB", str(env_recording))
    monkeypatch.setattr(cli, "LOG_DIR", tmp_path / "logs")
    with (
        patch.object(
            replay_module, "stream_types_of", wraps=replay_module.stream_types_of
        ) as open_spy,
        patch.object(cli, "_run_registered") as deploy,
    ):
        try:
            argv = [
                "--viewer",
                "none",
                "--replay-db",
                "go2_short",
                "run",
                "-c",
                str(config_file),
            ]
            result = CliRunner().invoke(main, [*argv, *run_args])
        finally:
            if hasattr(global_config, "apply_resolved"):
                global_config.apply_resolved(saved_globals, saved_fields_set)
            else:
                global_config.update(**saved_globals)

    assert result.exit_code == expected_exit, result.output
    if expected_speed is None:
        assert "finite" in result.output and open_spy.call_count == 0 and not deploy.called
    else:
        blueprint, parsed, _ = deploy.call_args.args
        ports = [
            stream.name
            for atom in blueprint.active_blueprints
            if atom.name == "replay"
            for stream in atom.streams
        ]
        assert open_spy.call_count == 1 and ports == ["words"]
        assert Path(parsed.module_kwargs("replay")["dataset"]).resolve() == recording.resolve()
        assert parsed.module_kwargs("replay")["speed"] == expected_speed


def test_replay_reports_missing_recording_package(
    stubbed_run: dict[str, Any], mocker: MockerFixture, tmp_path: Path
) -> None:
    recording = tmp_path / "legacy.mcap"
    recording.touch()
    hint = f"a legacy Go2 DDS recording needs dimos-unitree: {install_command('dimos-unitree')}"
    mocker.patch("dimos.memory.replay_module.open_store", side_effect=MissingPackageError(hint))

    result = CliRunner().invoke(
        main, ["--viewer", "none", "run", "replay", "--replay.dataset", str(recording)]
    )

    assert result.exit_code == 1
    assert f"Error: {hint}" in result.output
    assert isinstance(result.exception, SystemExit)
    assert stubbed_run == {}
