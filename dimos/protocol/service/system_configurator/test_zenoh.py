#!/usr/bin/env python3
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

"""The memlock configurator, and zenoh shared memory only under an unlimited memlock."""

import platform
import resource

import pytest

from dimos.protocol.service import zenohservice
from dimos.protocol.service.system_configurator import zenoh as zenoh_mod
from dimos.protocol.service.system_configurator.zenoh import MemlockConfiguratorLinux
from dimos.protocol.service.system_configurator.zenoh_config import zenoh_configurators

MB = 1024 * 1024
UNLIMITED = resource.RLIM_INFINITY
USER = "testuser"


@pytest.fixture
def limit(monkeypatch):
    """A fake RLIMIT_MEMLOCK on Linux; set it with limit(soft, hard)."""
    state = {"limit": (UNLIMITED, UNLIMITED)}
    monkeypatch.setattr(zenoh_mod.platform, "system", lambda: "Linux")
    monkeypatch.setattr(resource, "getrlimit", lambda _: state["limit"])
    monkeypatch.setattr(resource, "setrlimit", lambda _, value: state.__setitem__("limit", value))

    def set_limit(soft: int, hard: int | None = None) -> dict:
        state["limit"] = (soft, soft if hard is None else hard)
        return state

    return set_limit


def _configurator(monkeypatch, persisted: str | None = None) -> MemlockConfiguratorLinux:
    """A configurator over the fake rlimit and an optional pam_limits file."""
    monkeypatch.setattr(zenoh_mod, "LIMITS_FILE", _StubPath(persisted))
    monkeypatch.setattr(MemlockConfiguratorLinux, "_user", property(lambda self: USER))
    return MemlockConfiguratorLinux()


class _StubPath:
    """Stands in for LIMITS_FILE without touching /etc."""

    def __init__(self, text: str | None) -> None:
        self._text = text

    def read_text(self) -> str:
        if self._text is None:
            raise OSError("no such file")
        return self._text

    def __str__(self) -> str:
        return "/etc/security/limits.d/99-dimos-memlock.conf"


def test_unlimited_passes(monkeypatch, limit):
    limit(UNLIMITED)
    assert _configurator(monkeypatch).check() is True


def test_any_finite_limit_fails(monkeypatch, limit):
    """A receiver locks every same-host peer's segments, so no finite limit is enough."""
    limit(64 * MB)
    assert _configurator(monkeypatch).check() is False


def test_explanation_is_silent_when_configured(monkeypatch, limit):
    limit(UNLIMITED)
    assert _configurator(monkeypatch).explanation() is None


def test_explanation_names_the_command_and_limit(monkeypatch, limit):
    limit(65536)
    text = _configurator(monkeypatch).explanation()
    assert text is not None
    assert "prlimit" in text and "--memlock=unlimited:unlimited" in text
    assert "65536" in text


def test_fix_is_not_critical(monkeypatch, limit):
    """Zenoh runs without shared memory, so a declined fix must not abort startup."""
    limit(65536)
    assert _configurator(monkeypatch).critical is False


def test_configurators_are_linux_only():
    expected = 1 if platform.system() == "Linux" else 0
    assert len(zenoh_configurators()) == expected


def test_soft_limit_is_raised_when_hard_limit_is_unlimited(monkeypatch, limit):
    """Raising soft up to hard needs no privileges, so it must not prompt."""
    state = limit(8 * MB, UNLIMITED)
    assert _configurator(monkeypatch).check() is True
    assert state["limit"] == (UNLIMITED, UNLIMITED)


def test_user_scoped_drop_in_stops_the_prompt(monkeypatch, limit):
    """pam_limits only applies at login; re-asking every run would never help."""
    limit(8 * MB)
    configurator = _configurator(monkeypatch, persisted=f"{USER}\t-\tmemlock\tunlimited\n")
    assert configurator.check() is True
    assert configurator.explanation() is None


def test_wildcard_drop_in_still_counts(monkeypatch, limit):
    limit(8 * MB)
    assert _configurator(monkeypatch, persisted="*\t-\tmemlock\tunlimited\n").check() is True


def test_drop_in_for_another_user_is_ignored(monkeypatch, limit):
    limit(8 * MB)
    persisted = "somebodyelse\t-\tmemlock\tunlimited\n"
    assert _configurator(monkeypatch, persisted=persisted).check() is False


def test_finite_drop_in_still_prompts(monkeypatch, limit):
    """The 64 MiB drop-in older dimos wrote is not enough either."""
    limit(8 * MB)
    persisted = f"{USER}\t-\tmemlock\t65536\n"
    assert _configurator(monkeypatch, persisted=persisted).check() is False


def test_unparseable_drop_in_still_prompts(monkeypatch, limit):
    limit(8 * MB)
    assert _configurator(monkeypatch, persisted="garbage\n").check() is False


def test_sessions_turn_shared_memory_off_under_a_finite_limit(monkeypatch, limit):
    monkeypatch.setattr(zenohservice.global_config, "zenoh_shm", True)
    limit(65536)
    config = zenohservice.ZenohConfig()
    assert config.shm is False
    assert config.to_wire()["shm"] is False


def test_sessions_keep_shared_memory_under_an_unlimited_limit(monkeypatch, limit):
    monkeypatch.setattr(zenohservice.global_config, "zenoh_shm", True)
    limit(UNLIMITED)
    assert zenohservice.ZenohConfig().shm is True


def test_shared_memory_is_not_gated_off_linux(monkeypatch, limit):
    monkeypatch.setattr(zenohservice.global_config, "zenoh_shm", True)
    monkeypatch.setattr(zenoh_mod.platform, "system", lambda: "Darwin")
    limit(65536)
    assert zenohservice.ZenohConfig().shm is True
