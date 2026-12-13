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

"""Zenoh's shared-memory transport needs an unlimited locked-memory limit."""

from __future__ import annotations

import os
from pathlib import Path
import pwd
import resource
import subprocess
import tempfile

from dimos.protocol.service.system_configurator.base import SystemConfigurator
from dimos.utils import prompt
from dimos.utils.logging_config import setup_logger

logger = setup_logger()

# pam_limits reads this at login, so it never helps the run that writes it --
# fix() raises the live process for that. Scoped to the invoking user rather
# than "*": rlimits have no per-application granularity, so the user is the
# narrowest domain pam_limits can express.
LIMITS_FILE = Path("/etc/security/limits.d/99-dimos-memlock.conf")


class MemlockConfiguratorLinux(SystemConfigurator):
    """Raise RLIMIT_MEMLOCK so zenoh can lock its shared-memory pool."""

    # Not critical so a run without sudo (a systemd unit, CI) still starts, warned.
    critical = False

    def __init__(self) -> None:
        self.soft, self.hard = resource.getrlimit(resource.RLIMIT_MEMLOCK)

    @property
    def _prlimit_cmd(self) -> list[str]:
        return [
            "prlimit",
            f"--pid={os.getpid()}",
            "--memlock=unlimited:unlimited",
        ]

    # Under any finite memlock zenoh still negotiates shm, then drops every large message (mlock ENOMEM) and leaks.
    @staticmethod
    def _sufficient(value: int) -> bool:
        return value == resource.RLIM_INFINITY

    @property
    def _user(self) -> str:
        return str(pwd.getpwuid(os.getuid()).pw_name)

    def _persisted_unlimited(self) -> bool:
        """Whether the drop-in gives this user an unlimited memlock."""
        try:
            lines = LIMITS_FILE.read_text().splitlines()
        except OSError:
            return False
        for line in lines:
            # A limits.conf entry: <domain> <type> <item> <value>
            match line.split():
                case [domain, _, "memlock", ("unlimited" | "infinity" | "-1")] if domain in (
                    self._user,
                    "*",
                ):
                    return True
        return False

    @staticmethod
    def _describe(value: int) -> str:
        return "unlimited" if value == resource.RLIM_INFINITY else f"{value // 1024 // 1024}MB"

    def check(self) -> bool:
        self.soft, self.hard = resource.getrlimit(resource.RLIMIT_MEMLOCK)
        if self._sufficient(self.soft):
            return True
        # Raising the soft limit up to the hard limit needs no privileges, so a
        # generous hard limit means there is nothing to ask about.
        if self._sufficient(self.hard):
            resource.setrlimit(resource.RLIMIT_MEMLOCK, (self.hard, self.hard))
            self.soft, self.hard = resource.getrlimit(resource.RLIMIT_MEMLOCK)
            logger.info("Raised RLIMIT_MEMLOCK soft limit to unlimited")
            return True
        # The drop-in is written but pam_limits only reads it at login, so this
        # session is stuck low. Asking again every run would never help -- say
        # what actually clears it instead.
        if self._persisted_unlimited():
            logger.warning(
                "%s is configured but this login session still has a %s locked-memory "
                "limit; log out and back in to pick it up. Until then zenoh drops large "
                "same-host messages. This run: sudo %s",
                LIMITS_FILE,
                self._describe(self.soft),
                " ".join(self._prlimit_cmd),
            )
            return True
        return False

    def explanation(self) -> str | None:
        if self.check():
            return None
        return (
            f"Zenoh shared memory: locked-memory limit is {self._describe(self.soft)}, "
            "it must be unlimited. Below that zenoh silently drops large same-host "
            "messages (mlock fails with ENOMEM) and leaks memory on every drop.\n"
            f"- This run: sudo {' '.join(self._prlimit_cmd)}\n"
            f"- Future logins: write {LIMITS_FILE} for user {self._user} "
            "(needs a re-login to take effect)\n"
            "- systemd units: LimitMEMLOCK=infinity"
        )

    def fix(self) -> None:
        # Raise the running process first: children inherit it, and unlike the
        # limits.d file this takes effect without logging out.
        prompt.sudo_run(*self._prlimit_cmd, check=True, text=True, capture_output=True)
        self.soft, self.hard = resource.getrlimit(resource.RLIMIT_MEMLOCK)
        logger.info("Raised RLIMIT_MEMLOCK to unlimited for this run")
        self._persist()

    def _persist(self) -> None:
        """Write the pam_limits drop-in so this user's next login starts configured."""
        content = (
            "# Written by dimos: zenoh drops shared-memory messages under any finite memlock.\n"
            f"{self._user}\t-\tmemlock\tunlimited\n"
        )
        try:
            with tempfile.NamedTemporaryFile("w", suffix=".conf", delete=False) as handle:
                handle.write(content)
                staged = handle.name
            prompt.sudo_run("install", "-m", "644", staged, str(LIMITS_FILE), check=True, text=True)
            os.unlink(staged)
            logger.info("Wrote %s for user %s (applies at next login)", LIMITS_FILE, self._user)
        except subprocess.CalledProcessError as error:
            # The live process is already fixed; persistence is a bonus.
            logger.warning("Could not write %s: rc=%d", LIMITS_FILE, error.returncode)
