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

"""
Prompts that are safe to call in modules (despite potentially no stdin, or potentially a TUI that eats/controls the stdin)
"""

from __future__ import annotations

import os
import subprocess
import sys
from threading import Lock
from typing import Any

_ask_lock = Lock()


def confirm(message: str, *, default: bool = True) -> bool:
    """Ask yes/no.

    In non-interactive mode (no tty), returns *default* without prompting
    — useful for daemons and CI where stdin is unavailable.

    In interactive mode, no default is pre-selected so the user must
    explicitly type ``y`` or ``n``.  This prevents accidental Enter-mashing
    from silently triggering system changes (some of which require sudo).
    """
    if not sys.stdin.isatty():
        return default
    import typer

    # No default in interactive mode — require explicit y/n
    return typer.confirm(message)


def _discard_typeahead() -> bool:
    """Discard queued terminal input and report whether the last line was unfinished."""
    partial = False
    if sys.platform == "win32":
        import msvcrt

        while msvcrt.kbhit():
            partial = msvcrt.getwch() not in ("\r", "\n")
    else:
        import termios

        if sys.stdout.isatty():
            termios.tcdrain(sys.stdout)
        fd = sys.stdin.fileno()
        saved = termios.tcgetattr(fd)
        # Expose unfinished lines and let reads return immediately when the queue is empty.
        drain = termios.tcgetattr(fd)
        drain[3] &= ~termios.ICANON
        drain[6][termios.VMIN] = drain[6][termios.VTIME] = 0
        try:
            termios.tcsetattr(fd, termios.TCSANOW, drain)
            # Read through stdin so this also consumes any text it has buffered.
            while queued := sys.stdin.read(4096):
                partial = not queued.endswith("\n")
        finally:
            termios.tcsetattr(fd, termios.TCSANOW, saved)
    return partial


def ask(question: str) -> str:
    """Read a fresh reply. Reject a line that began before the question was visible."""
    with _ask_lock:
        print(question, end="", flush=True)
        partial = sys.stdin.isatty() and _discard_typeahead()
        reply = input()
        return "" if partial else reply


def sudo_run(*args: Any, **kwargs: Any) -> subprocess.CompletedProcess[str]:
    """Run a command, prepending sudo if not already root.

    Without a tty on stdin nobody is there to type a password, so sudo runs with
    ``-n`` and fails at once instead of prompting on the controlling terminal.
    Passwordless sudo still works.
    """
    try:
        is_root = os.geteuid() == 0
    except AttributeError:
        is_root = False
    if is_root:
        return subprocess.run(list(args), **kwargs)
    sudo = ["sudo"] if sys.stdin.isatty() else ["sudo", "-n"]
    return subprocess.run([*sudo, *args], **kwargs)
