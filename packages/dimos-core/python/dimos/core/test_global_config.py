# Copyright 2025-2026 Dimensional Inc.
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

from concurrent.futures import ThreadPoolExecutor
import os
from pathlib import Path
from threading import Barrier, BrokenBarrierError
from typing import Any

from pydantic import ValidationError
import pytest

from dimos.core.coordination.blueprint_config.errors import BlueprintConfigError
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.domain_id import default_domain_id
from dimos.core.global_config import GlobalConfig, _config_lock
from dimos.utils.testing.domain_process import run_domain_probe


@pytest.mark.parametrize("robot_ips", [None, "", "   ", " , , "])
def test_processed_robot_ips_rejects_empty_configuration(robot_ips: str | None) -> None:
    config = GlobalConfig(robot_ips=robot_ips)

    with pytest.raises(ValueError, match="ROBOT_IPS.*--robot-ips"):
        config.processed_robot_ips  # noqa: B018


def test_processed_robot_ips_strips_whitespace_and_ignores_empty_entries() -> None:
    config = GlobalConfig(robot_ips=" 192.0.2.10, ,192.0.2.11, ")

    assert config.processed_robot_ips == ("192.0.2.10", "192.0.2.11")


class TestGlobalConfigSecurityDefaults:
    """Network services must bind to localhost by default (not 0.0.0.0)."""

    def test_listen_host_defaults_to_localhost(self) -> None:
        config = GlobalConfig()
        assert config.listen_host == "127.0.0.1", (
            f"listen_host must default to 127.0.0.1, got {config.listen_host}"
        )


def test_dotenv_is_ignored_under_pytest(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    (tmp_path / ".env").write_text("ROBOT_IP=192.0.2.17\n")
    monkeypatch.chdir(tmp_path)
    monkeypatch.delenv("ROBOT_IP", raising=False)

    assert GlobalConfig().robot_ip is None


def test_explicit_dotenv_files_and_encoding_under_pytest(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(os, "environ", {})
    first = tmp_path / "first.env"
    second = tmp_path / "second.env"
    first.write_text("G__DOMAIN_ID=first\nROBOT_MODEL=café\n", encoding="latin-1")
    second.write_text("G__DOMAIN_ID=second\n")

    config = GlobalConfig(_env_file=(first, second), _env_file_encoding="latin-1")

    assert config.domain_id == "second"
    assert config.robot_model == "café"


def _dotenv_choices() -> list[tuple[str, str | None]]:
    configs = [
        GlobalConfig(),
        GlobalConfig(_env_file=None),
        GlobalConfig(_env_file=".env"),
        GlobalConfig(_env_file="settings/other.env"),
    ]
    return [(config.domain_id, config.robot_ip) for config in configs]


def test_only_default_dotenv_searches_the_workspace(tmp_path: Path) -> None:
    (tmp_path / ".git").mkdir()
    (tmp_path / ".env").write_text("G__DOMAIN_ID=workspace\nROBOT_IP=192.0.2.1\n")
    subdir = tmp_path / "subdir"
    (subdir / "settings").mkdir(parents=True)
    (subdir / "settings/other.env").write_text("DIMOS_DOMAIN_ID=other\nROBOT_IP=192.0.2.2\n")

    automatic = default_domain_id(subdir)
    assert run_domain_probe(_dotenv_choices, cwd=subdir) == [
        ["workspace", "192.0.2.1"],
        [automatic, None],
        [automatic, None],
        ["other", "192.0.2.2"],
    ]


@pytest.mark.parametrize(
    ("environment", "expected"),
    [
        ({"G__DOMAIN_ID": "alpha"}, "alpha"),
        ({"G__DIMOS_DOMAIN_ID": "alpha"}, "alpha"),
        ({"G__ZENOH_DOMAIN": "alpha"}, "alpha"),
        ({"g__zenoh-domain": "alpha"}, "alpha"),
        ({"G__DOMAIN_ID": "", "ZENOH_DOMAIN": "legacy"}, ""),
        ({"DOMAIN_ID": "bare", "g__dimos-domain_id": "primary"}, "primary"),
        ({"G__DOMAIN_ID": "grouped", "DIMOS_DOMAIN_ID": "primary"}, "primary"),
        ({"G__DOMAIN_ID": "grouped", "DOMAIN_ID": "bare"}, "grouped"),
        ({"DOMAIN_ID": "bare", "G__DOMAIN_ID": "grouped"}, "bare"),
    ],
)
def test_grouped_domains_match_blueprint_precedence(
    environment: dict[str, str], expected: str, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.setattr(os, "environ", environment)
    parsed = BlueprintConfigParser.preparse_global_config(environ=environment)
    config = GlobalConfig()

    assert config.domain_id == parsed["domain_id"] == expected
    assert "domain_id" in config.model_fields_set
    assert GlobalConfig(domain_id="explicit").domain_id == "explicit"


def test_grouped_simulation_accepts_explicit_correction(monkeypatch: pytest.MonkeyPatch) -> None:
    environment = {"G__SIMULATION": "mujco"}
    monkeypatch.setattr(os, "environ", environment)
    with pytest.raises(ValidationError, match="mujco"):
        GlobalConfig()
    with pytest.raises(BlueprintConfigError, match="mujco"):
        BlueprintConfigParser.preparse_global_config(environ=environment)

    parsed = BlueprintConfigParser.preparse_global_config(["--simulation="], environ=environment)
    assert GlobalConfig(simulation="").simulation == parsed["simulation"] == ""


def _domain_aliases() -> list[str]:
    settings = GlobalConfig()
    return [settings.domain_id, settings.zenoh_domain]


def test_global_config_env_aliases_and_precedence(tmp_path: Path) -> None:
    for env, expected in [
        ({}, default_domain_id(tmp_path)),
        ({"DIMOS_DOMAIN_ID": ""}, ""),
        ({"ZENOH_DOMAIN": "legacy-dom"}, "legacy-dom"),
        ({"ZENOH_DOMAIN": "legacy-dom", "DIMOS_DOMAIN_ID": "primary-dom"}, "primary-dom"),
    ]:
        assert run_domain_probe(_domain_aliases, cwd=tmp_path, env=env) == [expected, expected]
    assert GlobalConfig(domain_id="5").domain_id == "5"
    for invalid in (5, "bad/slash"):
        with pytest.raises(ValidationError):
            GlobalConfig.model_validate({"domain_id": invalid})


def test_global_updates_validate_together_before_changing_the_instance() -> None:
    config = GlobalConfig(n_workers=2)
    before = config.model_dump()
    with pytest.raises(ValidationError, match="zenoh_connect_timeout"):
        config.update(n_workers=8, zenoh_connect_timeout=-1)
    assert config.model_dump() == before
    with pytest.raises(AttributeError, match="typo"):
        config.update(n_workers=8, typo="value")
    assert config.model_dump() == before
    config.update(zenoh_domain="legacy", n_workers=8)
    assert (config.domain_id, config.n_workers) == ("legacy", 8)


def test_private_settings_can_change_during_global_lookup() -> None:
    config = GlobalConfig()
    with ThreadPoolExecutor(1) as worker, _config_lock:
        worker.submit(config.update, n_workers=3).result(timeout=5)
        worker.submit(setattr, config, "simulation", "DiMsIm").result(timeout=5)
    assert (config.n_workers, config.simulation) == (3, "dimsim")


def test_concurrent_updates_preserve_both_settings(monkeypatch: pytest.MonkeyPatch) -> None:
    config = GlobalConfig()
    rendezvous = Barrier(2)
    original_dump = GlobalConfig.model_dump

    def overlapping_snapshot(self: GlobalConfig) -> dict[str, Any]:
        snapshot = original_dump(self)
        # If updates are serialized, only the first writer can reach this point.
        try:
            rendezvous.wait(timeout=0.5)
        except BrokenBarrierError:
            pass
        return snapshot

    monkeypatch.setattr(GlobalConfig, "model_dump", overlapping_snapshot)
    with ThreadPoolExecutor(2) as workers:
        first = workers.submit(config.update, n_workers=19)
        second = workers.submit(config.update, robot_width=8.0)
        first.result()
        second.result()
    assert (config.n_workers, config.robot_width) == (19, 8.0)
