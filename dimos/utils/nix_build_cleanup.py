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

"""After a `nix build` replaces `result`, delete what only the old build used."""

import os
from pathlib import Path
import subprocess


def nix_result(build_command: str, cwd: str | None) -> str | None:
    """The store path `result` points at, for a `nix build` command."""
    result = Path(cwd or ".") / "result"
    if not build_command.startswith("nix build") or not result.exists():
        return None
    return os.path.realpath(result)


def free_old_build(old: str | None, new: str | None) -> None:
    """Delete old's closure minus new's; nix refuses paths still in use, which are skipped."""
    if old is None or new is None or old == new:
        return
    old_closure, new_closure = (
        set(
            subprocess.run(
                ["nix", "path-info", "-r", path], capture_output=True, text=True
            ).stdout.split()
        )
        for path in (old, new)
    )
    doomed = old_closure - new_closure
    # One path per call: a path's users must go first, so repeat until a pass deletes nothing.
    while doomed:
        for path in list(doomed):
            subprocess.run(["nix", "store", "delete", path], capture_output=True)
        left = {path for path in doomed if os.path.exists(path)}
        if left == doomed:
            return
        doomed = left
