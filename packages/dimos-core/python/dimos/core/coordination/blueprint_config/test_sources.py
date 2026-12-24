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
from structlog.testing import capture_logs

from dimos.core.coordination.blueprint_config.errors import BlueprintConfigError
from dimos.core.coordination.blueprint_config.parser import BlueprintConfigParser
from dimos.core.coordination.blueprint_config.sources import read_config_file
from dimos.core.global_config import GlobalConfig, global_config as process_global_config
from dimos.core.module import Module, ModuleConfig


class PrimaryConfig(ModuleConfig):
    speed: float = 1.0


class PrimaryModule(Module):
    config: PrimaryConfig


def test_explicit_empty_environment_does_not_leak_process_global_mutations() -> None:
    previous_robot_ip = process_global_config.robot_ip
    process_global_config.update(robot_ip="198.51.100.7")
    try:
        parsed = BlueprintConfigParser(PrimaryModule.blueprint()).parse(environ={})
    finally:
        process_global_config.update(robot_ip=previous_robot_ip)

    assert parsed.global_config_values()["robot_ip"] is None


def test_default_environment_reads_dotenv_at_environment_precedence(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    (tmp_path / ".env").write_text("ROBOT_IP=192.0.2.17\nPRIMARYMODULE__SPEED=3.5\n")
    config_path = tmp_path / "config.json"
    config_path.write_text('{"g":{"robot_ip":"config"},"primarymodule":{"speed":2}}')
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr("dimos.core.coordination.blueprint_config.sources.ENV_FILE", ".env")
    monkeypatch.delenv("ROBOT_IP", raising=False)

    parsed = BlueprintConfigParser(PrimaryModule.blueprint()).parse(
        config_path=config_path,
    )

    assert parsed.global_config_values()["robot_ip"] == "192.0.2.17"
    assert parsed.module_kwargs("primarymodule")["speed"] == 3.5


def test_global_aliases_follow_source_precedence(tmp_path: Path) -> None:
    path = tmp_path / "config.json"
    path.write_text('{"G":{"DIMOS_TRANSPORT":"lcm","N_WORKERS":5}}')
    parser = BlueprintConfigParser(PrimaryModule.blueprint())
    cli = ["--transport=zenoh"]

    assert parser.parse(config_path=path, environ={}).global_config["transport"] == "lcm"
    assert (
        parser.preparse_global_config(environ={"G__DIMOS_TRANSPORT": "lcm"})["transport"] == "lcm"
    )
    for values in (
        parser.preparse_global_config(cli, config_path=path, environ={}),
        parser.parse(cli, config_path=path, environ={}).explicit_global_config_values(),
        parser.parse(config_path=path, environ={"TRANSPORT": "zenoh"}).global_config_values(),
        parser.parse(cli, config_path=path, environ={}).file_and_cli["g"],
    ):
        assert values["transport"] == "zenoh"
        assert values["n_workers"] == 5
        assert "DIMOS_TRANSPORT" not in values


def test_help_keeps_valid_exports_while_another_corrects_the_file(tmp_path: Path) -> None:
    path = tmp_path / "config.json"
    path.write_text('{"G":{"n_workers":"bad"}}')
    env = {"G__ROBOT_IP": "mock", "N_WORKERS": "3", "ZENOH_CONNECT_TIMEOUT": "-1"}
    preparse = BlueprintConfigParser.preparse_global_config

    values = preparse(config_path=path, environ=env, for_help=True)
    assert (values["robot_ip"], values["n_workers"]) == ("mock", 3)
    assert values["zenoh_connect_timeout"] == 1.0
    corrected = preparse(["--n-workers=4"], config_path=path, environ=env, for_help=True)
    assert corrected["n_workers"] == 4

    with pytest.raises(BlueprintConfigError, match="zenoh_connect_timeout"):
        preparse(config_path=path, environ=env)
    with pytest.raises(BlueprintConfigError, match="n_workers"):
        preparse(environ=env, global_overrides={"n_workers": "bad"}, for_help=True)
    del env["N_WORKERS"]
    with pytest.raises(BlueprintConfigError, match="n_workers"):
        preparse(config_path=path, environ=env, for_help=True)


def test_environment_aliases_follow_source_and_model_order(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    path = tmp_path / ".env"
    path.write_text("TRANSPORT=lcm\nDIMOS_TRANSPORT=lcm\n")
    monkeypatch.setattr("dimos.core.coordination.blueprint_config.sources.ENV_FILE", str(path))
    monkeypatch.setattr(os, "environ", {"TRANSPORT": "zenoh"})
    parser = BlueprintConfigParser(PrimaryModule.blueprint())
    for env, expected in (
        (None, "zenoh"),
        ({"DIMOS_TRANSPORT": "lcm", "TRANSPORT": "zenoh"}, "lcm"),
        ({"TRANSPORT": "zenoh", "DIMOS_TRANSPORT": "lcm"}, "lcm"),
        ({"G__DIMOS_TRANSPORT": "lcm", "TRANSPORT": "zenoh"}, "zenoh"),
        ({"TRANSPORT": "zenoh", "G__DIMOS_TRANSPORT": "lcm"}, "zenoh"),
    ):
        assert parser.preparse_global_config(environ=env)["transport"] == expected
        assert parser.parse(environ=env).global_config["transport"] == expected


def test_later_dotenv_file_wins_across_global_aliases(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    (tmp_path / ".git").mkdir()
    work = tmp_path / "work"
    work.mkdir()
    first = tmp_path / ".env"
    second = work / ".env"
    first.write_text("N_WORKERS=invalid\nDIMOS_TRANSPORT=lcm\n")
    second.write_text("G__N_WORKERS=3\nG__TRANSPORT=zenoh\n")
    monkeypatch.chdir(work)
    monkeypatch.setattr(os, "environ", {})
    monkeypatch.setattr("dimos.core.coordination.blueprint_config.sources.ENV_FILE", ".env")

    settings = GlobalConfig(_env_file=(first, second))
    parser = BlueprintConfigParser(PrimaryModule.blueprint())
    assert (settings.n_workers, settings.transport) == (3, "zenoh")
    for values in (parser.preparse_global_config(), parser.parse().global_config):
        assert (values["n_workers"], values["transport"]) == (3, "zenoh")


def test_programmatic_global_aliases_override_blueprint_pins() -> None:
    parser = BlueprintConfigParser(PrimaryModule.blueprint().global_config(DIMOS_TRANSPORT="lcm"))

    option = next(line for line in parser.format_help().splitlines() if "--g.transport " in line)
    assert "(default: lcm)" in option

    parsed = parser.parse(environ={}, overrides={"g": {"transport": "zenoh"}})
    assert parsed.explicit_global_config_values() == {"transport": "zenoh"}
    explicit = parser.parse(environ={}, global_overrides={"TRANSPORT": "zenoh"})
    assert explicit.explicit_global_config_values() == {"transport": "zenoh"}


def test_optional_environment_values_distinguish_null_from_empty(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    env = {
        "ROBOT_IP": "null",
        "G__RELAY_URL": "null",
        "G__ROBOT_MODEL": "",
        "G__ZENOH_GOSSIP": "null",
        "DOMAIN_ID": "null",
    }
    monkeypatch.setattr(os, "environ", env)
    parser = BlueprintConfigParser(PrimaryModule.blueprint())
    for values in (
        GlobalConfig().model_dump(),
        parser.preparse_global_config(environ=env),
        parser.parse(environ=env).global_config,
    ):
        assert values["robot_ip"] is None
        assert values["relay_url"] is None
        assert values["robot_model"] == ""
        assert values["zenoh_gossip"] is None
        assert values["domain_id"] == "null"


def test_config_file_errors_are_clear_but_missing_file_is_optional(tmp_path: Path) -> None:
    parser = BlueprintConfigParser(PrimaryModule.blueprint())
    parser.parse(config_path=tmp_path / "missing.json", environ={})

    invalid = tmp_path / "invalid.json"
    invalid.write_text("{")
    with pytest.raises(BlueprintConfigError, match="Invalid JSON"):
        parser.parse(config_path=invalid, environ={})

    not_an_object = tmp_path / "array.json"
    not_an_object.write_text("[]")
    with pytest.raises(BlueprintConfigError, match="must contain a JSON object"):
        parser.parse(config_path=not_an_object, environ={})


def test_config_path_that_is_a_directory_reads_as_absent(tmp_path: Path) -> None:
    assert read_config_file(tmp_path) == {}


@pytest.mark.parametrize("parse_method", ["parse", "preparse_global_config"])
@pytest.mark.parametrize(
    ("name", "replacement"),
    [
        ("UNITREE_AES_128_KEY", "GO2CONNECTION__AES_128_KEY"),
        ("XARM7_IP", "XARMCONNECTION__IP"),
        ("XARM6_IP", "XARMCONNECTION__IP"),
        ("LITE6_IP", "XARMCONNECTION__IP"),
        ("CAN_PORT", "PIPERCONNECTION__CAN_PORT"),
        ("DEVICE_PATH", "A750CONNECTION__DEVICE_PATH"),
        ("RELAY_KEY", "RELAYBRIDGEMODULE__RELAY_KEY"),
        ("typesafe_api_key", "TYPESAFENAVIGATIONAGENT__API_KEY"),
        ("DIMOS_API_KEY", "DIMOS_CLOUD_API_KEY"),
    ],
)
def test_removed_credentials_and_device_addresses_require_migration(
    parse_method: str, name: str, replacement: str
) -> None:
    parser = BlueprintConfigParser(PrimaryModule.blueprint())
    parse = getattr(parser, parse_method)

    with pytest.raises(BlueprintConfigError, match=f"{name} -> {replacement}") as error:
        parse(environ={name: "private-value"})
    assert "private-value" not in str(error.value)


@pytest.mark.parametrize(
    ("name", "replacement"),
    [
        ("NERF_SPEED", "REPLANNINGASTARPLANNER__NERF_SPEED"),
        ("ROBOT_ID", "RELAYBRIDGEMODULE__ROBOT_ID"),
        ("DIMSIM_PORT", "GO2CONNECTION__DIMSIM__PORT"),
        ("rerun_open", "RERUNBRIDGEMODULE__RERUN_OPEN"),
    ],
)
def test_other_removed_environment_names_warn_without_blocking_runs(
    name: str, replacement: str
) -> None:
    parser = BlueprintConfigParser(PrimaryModule.blueprint())

    with capture_logs() as logs:
        parsed = parser.parse(environ={name: "old-value", "PRIMARYMODULE__SPEED": "2"})

    assert parsed.module_kwargs("primarymodule") == {"speed": 2.0}
    assert len(logs) == 1
    assert logs[0]["log_level"] == "warning"
    assert logs[0]["replacements"] == {name: replacement}
    assert "old-value" not in str(logs)


def test_preparse_warns_for_removed_noncritical_environment() -> None:
    with capture_logs() as logs:
        values = BlueprintConfigParser.preparse_global_config(
            environ={"MCP_PORT": "9992", "ROBOT_IP": "192.0.2.17"}
        )

    assert values["robot_ip"] == "192.0.2.17"
    assert len(logs) == 1
    assert logs[0]["log_level"] == "warning"
    assert logs[0]["replacements"] == {"MCP_PORT": "MCPSERVER__PORT"}


def test_unrelated_mcp_timeout_environment_is_ignored() -> None:
    parser = BlueprintConfigParser(PrimaryModule.blueprint())
    with capture_logs() as logs:
        parsed = parser.parse(environ={"MCP_TIMEOUT": "120", "PRIMARYMODULE__SPEED": "2"})
        global_values = BlueprintConfigParser.preparse_global_config(environ={"MCP_TIMEOUT": "120"})

    assert parsed.module_kwargs("primarymodule") == {"speed": 2.0}
    assert "mcp_timeout" not in global_values
    assert logs == []


@pytest.mark.parametrize("field", ["mcp_port", "obstacle_avoidance", "mujoco_room"])
def test_removed_global_fields_are_rejected_in_config_files(tmp_path: Path, field: str) -> None:
    config_path = tmp_path / "old-config.json"
    config_path.write_text('{"g":{"' + field + '":1}}')

    with pytest.raises(BlueprintConfigError, match="Unknown global configuration.*" + field):
        BlueprintConfigParser.preparse_global_config(config_path=config_path, environ={})


def test_removed_global_fields_are_rejected_in_blueprints() -> None:
    blueprint = PrimaryModule.blueprint().global_config(obstacle_avoidance=False)

    with pytest.raises(
        BlueprintConfigError, match="Unknown global configuration.*obstacle_avoidance"
    ):
        BlueprintConfigParser(blueprint).parse(environ={})
