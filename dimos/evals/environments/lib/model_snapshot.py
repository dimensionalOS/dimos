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

"""Share identical immutable physics snapshots across evaluation artifacts."""

import hashlib
import os
from pathlib import Path

import mujoco


def save_model_snapshot(model: mujoco.MjModel, path: Path, shared_directory: Path) -> str:
    """Save a loadable MJB at the usual artifact path; store identical bytes once.

    A compiled apartment can exceed 600 MB. Seeds/references change MjData, so
    many trials use exactly the same MjModel. Hard links retain every artifact
    path without duplicating that payload. Both directories must be on the
    same filesystem. Snapshots are read-only and existing paths are never
    overwritten, including when a later caller would otherwise mutate a shared
    inode. A corrupt existing shared snapshot is an error, not trusted by name.
    """
    if path.exists():
        raise FileExistsError(f"Model snapshot already exists: {path}")
    mujoco.mj_saveModel(model, str(path))
    # mj_saveModel returns void and can leave an empty/partial file on ENOSPC
    # without raising a Python exception. Do not grade an unreplayable trial.
    # Present in the installed binding, absent from its type stubs.
    expected_size = mujoco.mj_sizeModel(model)  # type: ignore[attr-defined]
    if path.stat().st_size != expected_size:
        raise OSError(f"Incomplete model snapshot: {path}; expected {expected_size} bytes")
    with path.open("rb") as stream:
        digest = hashlib.file_digest(stream, "sha256").hexdigest()
    shared_directory.mkdir(parents=True, exist_ok=True)
    shared = shared_directory / f"{digest}.mjb"
    try:
        os.link(path, shared)
    except FileExistsError:
        with shared.open("rb") as stream:
            actual = hashlib.file_digest(stream, "sha256").hexdigest()
        if actual != digest:
            raise ValueError(f"Shared model snapshot checksum mismatch: {shared}")
        replacement = path.with_suffix(".link")
        os.link(shared, replacement)
        os.replace(replacement, path)
    shared.chmod(0o444)
    return digest
