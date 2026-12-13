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

"""The memlock configurator passes only an unlimited limit: any finite one drops messages."""

import platform
import resource

from dimos.protocol.service.system_configurator import zenoh as zenoh_mod
from dimos.protocol.service.system_configurator.zenoh import MemlockConfiguratorLinux
from dimos.protocol.service.system_configurator.zenoh_config import zenoh_configurators

UNLIMITED = resource.RLIM_INFINITY
MIB = 1024 * 1024
USER = "testuser"


def _configurator(
    monkeypatch, soft: int, hard: int | None = None, persisted: str | None = None
) -> MemlockConfiguratorLinux:
    """A configurator over a fake rlimit pair and an optional pam_limits file."""
    state = {"limit": (soft, soft if hard is None else hard)}
    monkeypatch.setattr(resource, "getrlimit", lambda _: state["limit"])
    monkeypatch.setattr(resource, "setrlimit", lambda _, value: state.__setitem__("limit", value))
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


def test_unlimited_passes(monkeypatch):
    assert _configurator(monkeypatch, UNLIMITED).check() is True


def test_systemd_default_fails(monkeypatch):
    assert _configurator(monkeypatch, 8 * MIB).check() is False


def test_64mib_fails(monkeypatch):
    """64 MiB already drops messages once 3 senders share a host."""
    assert _configurator(monkeypatch, 64 * MIB).check() is False


def test_huge_finite_limit_fails(monkeypatch):
    assert _configurator(monkeypatch, 64 * 1024 * MIB).check() is False


def test_explanation_is_silent_when_configured(monkeypatch):
    assert _configurator(monkeypatch, UNLIMITED).explanation() is None


def test_explanation_names_the_fix_and_the_limit(monkeypatch):
    text = _configurator(monkeypatch, 64 * MIB).explanation()
    assert text is not None
    assert "--memlock=unlimited:unlimited" in text
    assert "64MB" in text and "unlimited" in text
    assert "LimitMEMLOCK=infinity" in text


def test_fix_is_not_critical(monkeypatch):
    """A run without sudo (a systemd unit, CI) must still start, warned."""
    assert _configurator(monkeypatch, 8 * MIB).critical is False


def test_configurators_are_linux_only():
    expected = 1 if platform.system() == "Linux" else 0
    assert len(zenoh_configurators()) == expected


def test_soft_limit_is_raised_when_hard_limit_is_unlimited(monkeypatch):
    """Raising soft up to hard needs no privileges, so it must not prompt."""
    configurator = _configurator(monkeypatch, soft=8 * MIB, hard=UNLIMITED)
    assert configurator.check() is True
    assert resource.getrlimit(resource.RLIMIT_MEMLOCK) == (UNLIMITED, UNLIMITED)


def test_finite_hard_limit_still_prompts(monkeypatch):
    configurator = _configurator(monkeypatch, soft=8 * MIB, hard=1024 * MIB)
    assert configurator.check() is False


def test_user_scoped_unlimited_drop_in_stops_the_prompt(monkeypatch):
    """pam_limits only applies at login; re-asking every run would never help."""
    configurator = _configurator(
        monkeypatch, soft=8 * MIB, persisted=f"{USER}\t-\tmemlock\tunlimited\n"
    )
    assert configurator.check() is True
    assert configurator.explanation() is None


def test_wildcard_drop_in_still_counts(monkeypatch):
    configurator = _configurator(monkeypatch, soft=8 * MIB, persisted="*\t-\tmemlock\tinfinity\n")
    assert configurator.check() is True


def test_drop_in_for_another_user_is_ignored(monkeypatch):
    configurator = _configurator(
        monkeypatch, soft=8 * MIB, persisted="somebodyelse\t-\tmemlock\tunlimited\n"
    )
    assert configurator.check() is False


def test_old_64mib_drop_in_still_prompts(monkeypatch):
    """The 64 MiB file older dimos wrote is not enough, so it must be replaced."""
    configurator = _configurator(
        monkeypatch, soft=8 * MIB, persisted=f"{USER}\t-\tmemlock\t65536\n"
    )
    assert configurator.check() is False


def test_unparseable_drop_in_still_prompts(monkeypatch):
    configurator = _configurator(monkeypatch, soft=8 * MIB, persisted="garbage\n")
    assert configurator.check() is False


def test_persist_writes_unlimited(monkeypatch):
    configurator = _configurator(monkeypatch, soft=8 * MIB)
    written: list[str] = []
    monkeypatch.setattr(
        zenoh_mod.prompt,
        "sudo_run",
        lambda *args, **_: written.append(open(args[3]).read()),
    )
    configurator._persist()
    assert f"{USER}\t-\tmemlock\tunlimited" in written[0]
