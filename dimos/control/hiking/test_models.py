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

"""The explicit installer must never publish an unverified checkpoint."""

import hashlib
from pathlib import Path

import pytest
from pytest_mock import MockerFixture

from dimos.control.hiking import HikingPolicy, model_directory, models
from dimos.control.hiking.policy import CHECKPOINT_HASHES, CHECKPOINT_REVISION


def test_model_directory_and_offline_checks(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mocker: MockerFixture
) -> None:
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.delenv("DIMOS_HIKING_CHECKPOINTS", raising=False)
    assert model_directory() == tmp_path / ".cache/dimos/hiking/checkpoints"
    monkeypatch.setenv("DIMOS_HIKING_CHECKPOINTS", "~/custom")
    assert model_directory() == tmp_path / "custom"
    get = mocker.patch("requests.get", side_effect=AssertionError("unexpected network access"))
    assert models.main(["--check"]) == 1
    with pytest.raises(FileNotFoundError):
        HikingPolicy.from_directory(model_directory())
    assert not model_directory().exists()
    get.assert_not_called()


def test_explicit_install_checks_six_files_and_repairs_only_damaged_one(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mocker: MockerFixture
) -> None:
    directory = tmp_path / "checkpoints"
    monkeypatch.setenv("DIMOS_HIKING_CHECKPOINTS", str(tmp_path / "unused"))
    args = ["--directory", str(directory)]
    payload = b"fixture data"
    names = {
        f"{mode}/{file}"
        for mode in ("stand_onboard", "parkour_onboard_preview_stair")
        for file in ("params/env.yaml", "exported/actor.onnx", "exported/0-depth_encoder.onnx")
    }
    assert names == CHECKPOINT_HASHES.keys()
    monkeypatch.setattr(
        models, "CHECKPOINT_HASHES", dict.fromkeys(names, hashlib.sha256(payload).hexdigest())
    )
    get = mocker.patch("requests.get")
    response = get.return_value.__enter__.return_value
    response.status_code = 200
    response.iter_content.return_value = [payload[:4], payload[4:]]
    assert models.main(args) == 0
    assert not model_directory().exists()
    assert get.call_count == len(names)
    assert {call.args[0] for call in get.call_args_list} == {
        f"https://raw.githubusercontent.com/Haydenil/Hiking_deploy/{CHECKPOINT_REVISION}/"
        f"hiking-in-the-wild_Data%26Model/data%26model/checkpoints/{name}"
        for name in names
    }
    assert all(call.kwargs["allow_redirects"] is False for call in get.call_args_list)
    get.reset_mock()
    assert models.main([*args, "--check"]) == 0
    assert models.main(args) == 0
    damaged = directory / "stand_onboard/exported/actor.onnx"
    damaged.write_bytes(b"damaged")
    assert models.main([*args, "--check"]) == 1
    get.assert_not_called()
    assert models.main(args) == 0
    get.assert_called_once()
    assert damaged.read_bytes() == payload


@pytest.mark.parametrize("status", [200, 302, 404])
def test_failed_download_preserves_existing_file_and_cleans_up(
    status: int, tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mocker: MockerFixture
) -> None:
    monkeypatch.setenv("DIMOS_HIKING_CHECKPOINTS", str(tmp_path))
    existing = tmp_path / next(iter(CHECKPOINT_HASHES))
    existing.parent.mkdir(parents=True)
    existing.write_bytes(b"previous")
    response = mocker.patch("requests.get").return_value.__enter__.return_value
    response.status_code = status
    response.iter_content.return_value = [b"incorrect"]
    assert models.main([]) == 1
    assert existing.read_bytes() == b"previous"
    assert list(existing.parent.iterdir()) == [existing]
