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

import pytest

mujoco = pytest.importorskip("mujoco")

from dimos.evals.environments.lib.model_snapshot import save_model_snapshot


def test_identical_snapshots_share_storage_and_remain_independently_loadable(tmp_path):
    model = mujoco.MjModel.from_xml_string('<mujoco><option timestep="0.002"/></mujoco>')
    first, second, third = (tmp_path / name for name in ("first.mjb", "second.mjb", "third.mjb"))
    shared = tmp_path / "models"
    digest = save_model_snapshot(model, first, shared)
    assert save_model_snapshot(model, second, shared) == digest
    assert os.path.samefile(first, second)
    first.unlink()
    assert mujoco.MjModel.from_binary_path(str(second)).opt.timestep == 0.002
    assert second.stat().st_mode & 0o222 == 0
    model.opt.timestep = 0.004
    assert save_model_snapshot(model, third, shared) != digest
    assert not os.path.samefile(second, third)
    with pytest.raises(FileExistsError):
        save_model_snapshot(model, second, shared)
    assert mujoco.MjModel.from_binary_path(str(second)).opt.timestep == 0.002


def test_corrupt_shared_snapshot_is_rejected_without_discarding_new_model(tmp_path):
    model = mujoco.MjModel.from_xml_string("<mujoco/>")
    shared = tmp_path / "models"
    first, second = tmp_path / "first.mjb", tmp_path / "second.mjb"
    digest = save_model_snapshot(model, first, shared)
    cached = shared / f"{digest}.mjb"
    cached.unlink()
    cached.write_bytes(b"corrupt")
    with pytest.raises(ValueError, match="checksum mismatch"):
        save_model_snapshot(model, second, shared)
    assert not os.path.samefile(second, cached)
    assert mujoco.MjModel.from_binary_path(str(second)).nbody == 1


def test_silent_short_write_cannot_become_a_successful_snapshot(tmp_path, mocker):
    model = mujoco.MjModel.from_xml_string("<mujoco/>")
    path = tmp_path / "plant.mjb"
    mocker.patch.object(mujoco, "mj_saveModel", side_effect=lambda *args: path.write_bytes(b""))
    with pytest.raises(OSError, match="Incomplete model snapshot"):
        save_model_snapshot(model, path, tmp_path / "models")
    assert not (tmp_path / "models").exists()
