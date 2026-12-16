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

"""After a nix build replaces a module's executable, delete what only the old build used."""

import json
import os
import shutil
import subprocess


def nix_build_of(executable: str) -> str | None:
    """The nix store path an executable lives in, or None when it isn't a nix build's output."""
    real = os.path.realpath(executable)
    if (
        real == os.path.abspath(executable)
        or not os.path.exists(real)
        or shutil.which("nix") is None
    ):
        return None
    store_dir = subprocess.run(
        ["nix", "eval", "--raw", "--expr", "builtins.storeDir"], capture_output=True, text=True
    )
    inside = os.path.relpath(real, store_dir.stdout) if store_dir.returncode == 0 else ".."
    if inside.startswith(".."):
        return None
    return os.path.join(store_dir.stdout, inside.split(os.sep)[0])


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
    # The old build's other outputs (e.g. crate2nix's -lib) refer to it, so they go too.
    shown = json.loads(
        subprocess.run(["nix", "derivation", "show", old], capture_output=True, text=True).stdout
        or "{}"
    )
    # Newer nix wraps them in "derivations"; older nix keys them by full path at the top.
    for drv_path, drv in shown.get("derivations", shown).items():
        old_closure.add(os.path.join(os.path.dirname(old), drv_path))
        old_closure.update(
            os.path.join(os.path.dirname(old), out["path"])
            for out in drv["outputs"].values()
            if "path" in out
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
