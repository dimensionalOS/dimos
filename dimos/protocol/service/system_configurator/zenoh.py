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

"""Zenoh's shared-memory transport needs more locked memory than systemd grants."""

from __future__ import annotations

from functools import cache
import os
from pathlib import Path
import platform
import pwd
import resource
import subprocess
import tempfile

from dimos.protocol.service.system_configurator.base import SystemConfigurator
from dimos.utils import prompt
from dimos.utils.logging_config import setup_logger

logger = setup_logger()


def can_lock_shared_memory() -> bool:
    """Whether zenoh can lock every same-host peer's segments it receives (only an unlimited limit always can)."""
    if platform.system() != "Linux":
        return True
    soft, hard = resource.getrlimit(resource.RLIMIT_MEMLOCK)
    if hard == resource.RLIM_INFINITY and soft != hard:
        resource.setrlimit(resource.RLIMIT_MEMLOCK, (hard, hard))
        soft = hard
    if soft == resource.RLIM_INFINITY:
        return True
    _warn_shared_memory_off(soft)
    return False


@cache
def _warn_shared_memory_off(soft: int) -> None:
    logger.warning(
        "Zenoh shared memory is off: the locked-memory limit is %d bytes, it needs unlimited",
        soft,
    )


# pam_limits reads this at login, so it never helps the run that writes it --
# fix() raises the live process for that. Scoped to the invoking user rather
# than "*": rlimits have no per-application granularity, so the user is the
# narrowest domain pam_limits can express.
LIMITS_FILE = Path("/etc/security/limits.d/99-dimos-memlock.conf")


class MemlockConfiguratorLinux(SystemConfigurator):
    """Lift RLIMIT_MEMLOCK so zenoh can lock its shared-memory segments."""

    # Shared memory stays off under a finite limit, so a declined fix costs throughput, not correctness.
    critical = False

    def __init__(self) -> None:
        self.soft, self.hard = resource.getrlimit(resource.RLIMIT_MEMLOCK)

    @property
    def _prlimit_cmd(self) -> list[str]:
        return ["prlimit", f"--pid={os.getpid()}", "--memlock=unlimited:unlimited"]

    @property
    def _user(self) -> str:
        return str(pwd.getpwuid(os.getuid()).pw_name)

    def _persisted(self) -> bool:
        """Whether the drop-in lifts memlock for this user."""
        try:
            lines = LIMITS_FILE.read_text().splitlines()
        except OSError:
            return False
        return any(
            len(fields) == 4
            and fields[2] == "memlock"
            and fields[0] in (self._user, "*")
            and fields[3] in ("unlimited", "infinity", "-1")
            for fields in (line.split() for line in lines)
        )

    def check(self) -> bool:
        if can_lock_shared_memory():
            self.soft, self.hard = resource.getrlimit(resource.RLIMIT_MEMLOCK)
            return True
        self.soft, self.hard = resource.getrlimit(resource.RLIMIT_MEMLOCK)
        # The drop-in is written but pam_limits only reads it at login, so this
        # session is stuck low. Asking again every run would never help -- say
        # what actually clears it instead.
        if self._persisted():
            logger.warning(
                "%s is configured but this login session still has a %d-byte locked-memory "
                "limit; log out and back in to pick it up. Zenoh runs without shared "
                "memory until then.",
                LIMITS_FILE,
                self.soft,
            )
            return True
        return False

    def explanation(self) -> str | None:
        if self.check():
            return None
        return (
            f"Zenoh shared memory: locked-memory limit is {self.soft} bytes; zenoh locks "
            "every same-host peer's segments, so it needs unlimited. Zenoh runs without "
            "shared memory (slower same-host transport) until then.\n"
            f"- This run: sudo {' '.join(self._prlimit_cmd)}\n"
            f"- Future logins: write {LIMITS_FILE} for user {self._user} "
            "(needs a re-login to take effect)"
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
            f"# Written by dimos: zenoh's SHM segments must be lockable.\n"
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
