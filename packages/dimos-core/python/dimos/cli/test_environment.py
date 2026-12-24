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

from dotenv import load_dotenv
import pytest

from dimos.cli import environment
from dimos.hosted.config import HostConfig, write_settings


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


def test_load_cli_dotenv_keeps_workdir_host_values_out_of_host_config(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    checkout, workdir = tmp_path / "checkout", tmp_path / "workdir"
    checkout.mkdir()
    workdir.mkdir()
    (checkout / ".env").write_text(
        "ROBOT_IP=192.0.2.20\nHOST__CONNECT=tcp/${ROBOT_IP}:7447\n"
        "HOST__LISTEN=tcp/192.0.2.20:7447\nHOST__NAME=checkout-host\nSHARED=from-checkout\n"
    )
    (workdir / ".env").write_text("host__name=workdir-host\nHOST__TAGS=workdir-tags\nSHARED=cwd\n")
    (private := tmp_path / "host.env").write_text("HOST__NAME=private-host\n")
    monkeypatch.chdir(workdir)
    monkeypatch.setattr(environment, "DIMOS_PROJECT_ROOT", checkout)

    monkeypatch.setattr(environment, "IS_CHECKOUT", True)
    monkeypatch.setattr(
        os, "environ", {"ROBOT_IP": "192.0.2.51", "host__listen": "tcp/192.0.2.51:7447"}
    )
    environment.load_cli_dotenv()
    parent_env = dict(os.environ)
    repo = HostConfig(_env_file=checkout / ".env")
    assert os.environ["SHARED"] == "from-checkout"
    assert (repo.name, repo.tags, repo.connect, repo.listen) == (
        "checkout-host",
        "",
        "tcp/192.0.2.51:7447",
        "tcp/192.0.2.51:7447",
    )

    # Nested children inheriting parent's checkout env drop unchanged Host values,
    # keep non-Host dotenv values, and preserve explicit Host overrides.
    (checkout / ".env").write_text(
        "ROBOT_IP=192.0.2.20\nHOST__CONNECT=tcp/${ROBOT_IP}:7447\nHOST__NAME=changed-host\n"
    )
    monkeypatch.setattr(environment, "IS_CHECKOUT", False)
    monkeypatch.setattr(os, "environ", dict(parent_env))
    environment.load_cli_dotenv()
    pkg = HostConfig(_env_file=private)
    assert os.environ["SHARED"] == "from-checkout"
    assert (pkg.name, pkg.tags, pkg.connect) == ("private-host", "", "")

    monkeypatch.setattr(environment, "IS_CHECKOUT", True)
    monkeypatch.setattr(os, "environ", dict(parent_env))
    environment.load_cli_dotenv()
    updated = HostConfig(_env_file=checkout / ".env")
    assert (updated.name, updated.tags, updated.connect) == (
        "changed-host",
        "",
        "tcp/192.0.2.51:7447",
    )

    for is_checkout, env_file in ((False, private), (True, checkout / ".env")):
        monkeypatch.setattr(environment, "IS_CHECKOUT", is_checkout)
        monkeypatch.setattr(
            os,
            "environ",
            {**parent_env, "HOST__NAME": "explicit-host", "HOST__CONNECT": "tcp/10.0.0.1:7447"},
        )
        environment.load_cli_dotenv()
        overridden = HostConfig(_env_file=env_file)
        assert (overridden.name, overridden.tags, overridden.connect) == (
            "explicit-host",
            "",
            "tcp/10.0.0.1:7447",
        )

    # Inherited dotenv ROBOT_IP (.20) must not shadow updated checkout .env (.51) for Host,
    # while ordinary expansions in either direction keep .20 and explicit exports (.77) win.
    (checkout / ".env").write_text("ROBOT_IP=192.0.2.20\nHOST__CONNECT=tcp/${ROBOT_IP}:7447\n")
    monkeypatch.setattr(os, "environ", {})
    environment.load_cli_dotenv()
    dotenv_parent = dict(os.environ)
    for checkout_body, workdir_body in (
        ("ZENOH_CONNECT=tcp/${ROBOT_IP}:7447\nHOST__CONNECT=${ZENOH_CONNECT}\n", ""),
        (
            "HOST__CONNECT=tcp/${ROBOT_IP}:7447\nZ_ALIAS=${HOST__CONNECT}\n"
            "ZENOH_CONNECT=${Z_ALIAS}\n",
            "",
        ),
        ("HOST__CONNECT=tcp/${ROBOT_IP}:7447\n", "ZENOH_CONNECT=${HOST__CONNECT}\n"),
    ):
        (checkout / ".env").write_text(f"ROBOT_IP=192.0.2.51\n{checkout_body}")
        (workdir / ".env").write_text(workdir_body)
        for env_in, want_ip, want_host in (
            (dict(dotenv_parent), "192.0.2.20", "tcp/192.0.2.51:7447"),
            ({**dotenv_parent, "ROBOT_IP": "192.0.2.77"}, "192.0.2.77", "tcp/192.0.2.77:7447"),
        ):
            monkeypatch.setattr(os, "environ", env_in)
            environment.load_cli_dotenv()
            assert (
                HostConfig(_env_file=checkout / ".env").connect,
                os.environ["ROBOT_IP"],
                os.environ["ZENOH_CONNECT"],
            ) == (want_host, want_ip, f"tcp/{want_ip}:7447")


def test_disabled_dotenv_reads_saved_host_settings(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(os, "environ", {"HOME": str(tmp_path), "PYTHON_DOTENV_DISABLED": "1"})
    monkeypatch.setattr(environment, "IS_CHECKOUT", True)
    monkeypatch.setattr(environment, "DIMOS_PROJECT_ROOT", tmp_path)
    monkeypatch.setattr("dimos.hosted.config.IS_CHECKOUT", True)
    saved = tmp_path / ".env"
    monkeypatch.setitem(HostConfig.model_config, "env_file", saved)
    saved.write_text("ROBOT_IP=192.0.2.51\n")
    write_settings({"listen": "tcp/127.0.0.1:7550"}, env_file=saved)

    environment.load_cli_dotenv()
    assert "ROBOT_IP" not in os.environ and "HOST__LISTEN" not in os.environ
    assert HostConfig().listen == "tcp/127.0.0.1:7550"
    monkeypatch.setenv("HOST__LISTEN", "tcp/127.0.0.1:7551")
    assert HostConfig().listen == "tcp/127.0.0.1:7551"


def test_disabled_dotenv_keeps_resolved_host_only_in_same_checkout(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    checkout, other, workdir = tmp_path / "checkout", tmp_path / "other", tmp_path / "workdir"
    for directory in (checkout, other, workdir):
        directory.mkdir()
    monkeypatch.chdir(workdir)
    monkeypatch.setattr(environment, "IS_CHECKOUT", True)
    monkeypatch.setattr(environment, "DIMOS_PROJECT_ROOT", checkout)
    monkeypatch.setattr("dimos.hosted.config.IS_CHECKOUT", True)
    monkeypatch.setitem(HostConfig.model_config, "env_file", checkout / ".env")
    (checkout / ".env").write_text(
        "ROBOT_IP=192.0.2.51\nHOST__CONNECT=tcp/${ROBOT_IP}:7447\nHOST__NAME=checkout-host\n"
    )
    (workdir / ".env").write_text("PYTHON_DOTENV_DISABLED=1\n")
    monkeypatch.setattr(os, "environ", {"HOME": str(tmp_path), "ROBOT_IP": "192.0.2.20"})

    # Older loaders ignore the opt-out. The CLI must stop before the enclosing .env.
    def load_when_enabled(path: Path) -> None:
        assert "PYTHON_DOTENV_DISABLED" not in os.environ
        load_dotenv(path)

    monkeypatch.setattr(environment, "load_dotenv", load_when_enabled)
    monkeypatch.setattr(
        environment, "workspace_dotenv_paths", lambda: (tmp_path / ".env", workdir / ".env")
    )
    environment.load_cli_dotenv()
    disabled_parent = dict(os.environ)
    assert HostConfig().connect == "tcp/192.0.2.20:7447"

    (checkout / ".env").write_text("HOST__CONNECT=tcp/192.0.2.51:7447\n")
    environment.load_cli_dotenv()
    assert HostConfig().connect == "tcp/192.0.2.20:7447"
    assert environment.DOTENV_KEYS_ENV not in environment.dotenv_keys()

    for env_in in (
        {**disabled_parent, "HOST__CONNECT": "tcp/192.0.2.77:7447"},
        {"host__connect": "tcp/192.0.2.77:7447", **disabled_parent},
    ):
        monkeypatch.setattr(os, "environ", env_in)
        environment.load_cli_dotenv()
        assert HostConfig().connect == "tcp/192.0.2.77:7447"

    (other / ".env").write_text("HOST__CONNECT=tcp/192.0.2.88:7447\n")
    monkeypatch.setattr(environment, "DIMOS_PROJECT_ROOT", other)
    monkeypatch.setitem(HostConfig.model_config, "env_file", other / ".env")
    monkeypatch.setattr(os, "environ", dict(disabled_parent))
    environment.load_cli_dotenv()
    assert "HOST__CONNECT" not in os.environ and "HOST__NAME" not in os.environ
    assert HostConfig().connect == "tcp/192.0.2.88:7447"

    (private := tmp_path / "host.env").write_text("HOST__NAME=private-host\n")
    monkeypatch.setattr(environment, "IS_CHECKOUT", False)
    monkeypatch.setattr(os, "environ", dict(disabled_parent))
    environment.load_cli_dotenv()
    pkg = HostConfig(_env_file=private)
    assert (pkg.name, pkg.connect) == ("private-host", "")


def test_clear_cli_dotenv_refreshes_inherited_dotenv_and_keeps_overrides(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    cwd, saved = tmp_path / "cwd", tmp_path / "saved"
    cwd.mkdir()
    saved.mkdir()
    (cwd / ".env").write_text("N_WORKERS=5\nSECRET_KEY=synth-secret\n")
    (saved / ".env").write_text("N_WORKERS=3\n")
    monkeypatch.setattr(environment, "IS_CHECKOUT", False)
    monkeypatch.chdir(cwd)
    monkeypatch.setattr(os, "environ", {})

    environment.load_cli_dotenv()
    inherited_env = dict(os.environ)
    assert "synth-secret" not in inherited_env[environment.DOTENV_KEYS_ENV]
    environment.clear_cli_dotenv()

    # Nested child inherits parent's dotenv values and refreshes them from saved cwd.
    monkeypatch.setattr(os, "environ", dict(inherited_env))
    environment.load_cli_dotenv()
    environment.clear_cli_dotenv()
    monkeypatch.chdir(saved)
    environment.load_cli_dotenv()
    assert os.environ["N_WORKERS"] == "3"
    assert "SECRET_KEY" not in os.environ

    # A later explicit override survives restart and leaves dotenv_keys().
    monkeypatch.chdir(cwd)
    monkeypatch.setattr(os, "environ", {**inherited_env, "N_WORKERS": "9"})
    environment.load_cli_dotenv()
    assert "N_WORKERS" not in environment.dotenv_keys()
    environment.clear_cli_dotenv()
    monkeypatch.chdir(saved)
    environment.load_cli_dotenv()
    assert os.environ["N_WORKERS"] == "9"

    # Legacy name-only and malformed non-ASCII markers fail safe without deleting exports.
    monkeypatch.setattr(
        os, "environ", {"REPLAY_DB": "exported.db", environment.DOTENV_KEYS_ENV: '["REPLAY_DB"]'}
    )
    assert "REPLAY_DB" in environment.dotenv_keys()
    environment.clear_cli_dotenv()
    assert os.environ["REPLAY_DB"] == "exported.db"

    monkeypatch.setattr(
        os,
        "environ",
        {"REPLAY_DB": "exported.db", environment.DOTENV_KEYS_ENV: '{"REPLAY_DB":"a:é"}'},
    )
    assert environment.dotenv_keys() == set()
    environment.clear_cli_dotenv()
    assert os.environ["REPLAY_DB"] == "exported.db"
