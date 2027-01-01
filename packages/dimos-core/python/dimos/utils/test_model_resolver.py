# Copyright 2026-2027 Dimensional Inc.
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

from hashlib import sha256
from pathlib import Path
from types import SimpleNamespace

import pytest
from pytest_mock import MockerFixture

from dimos.utils.data import resolve_model_uri


def test_local_paths_and_integrity(tmp_path: Path, monkeypatch: pytest.MonkeyPatch) -> None:
    path = tmp_path / "test weights.onnx"
    path.write_bytes(b"actor")
    monkeypatch.setenv("HOME", str(tmp_path))
    digest = sha256(b"actor").hexdigest()
    for uri in (path, "~/test weights.onnx"):
        assert resolve_model_uri(uri, sha256=digest.upper()) == path
    with pytest.raises(ValueError, match="digest mismatch"):
        resolve_model_uri(path, sha256="0" * 64)
    with pytest.raises(ValueError, match="64 hexadecimal characters"):
        resolve_model_uri(path, sha256="invalid")
    with pytest.raises(FileNotFoundError):
        resolve_model_uri(tmp_path / "missing")


@pytest.mark.parametrize(
    "uri, repo_type, revision",
    [
        ("hf://alice/policy/weights/actor.onnx", "model", "main"),
        ("hf://alice/policy@refs%2Fpr%2F1/weights/actor.onnx", "model", "refs/pr/1"),
        ("hf://datasets/alice/policy@v1/weights/actor.onnx", "dataset", "v1"),
        ("hf://spaces/alice/policy@v1/weights/actor.onnx", "space", "v1"),
    ],
)
def test_hub_uri(
    uri: str, repo_type: str, revision: str, tmp_path: Path, mocker: MockerFixture
) -> None:
    path = tmp_path / "actor.onnx"
    path.write_bytes(b"actor")
    resolve = mocker.patch(
        "huggingface_hub.HfFileSystem.resolve_path",
        return_value=SimpleNamespace(
            repo_id="alice/policy",
            path_in_repo="weights/actor.onnx",
            repo_type=repo_type,
            revision=revision,
        ),
    )
    download = mocker.patch("huggingface_hub.hf_hub_download", return_value=str(path))
    assert resolve_model_uri(uri, sha256=sha256(b"actor").hexdigest()) == path
    resolve.assert_called_once_with(uri)
    download.assert_called_once_with(
        repo_id="alice/policy",
        filename="weights/actor.onnx",
        repo_type=repo_type,
        revision=revision,
    )


@pytest.mark.parametrize(
    "uri", ["file:///tmp/actor.onnx", "https://huggingface.co/alice/policy/resolve/main/actor.onnx"]
)
def test_unsupported_model_uri(uri: str) -> None:
    with pytest.raises(ValueError, match="Unsupported model URI"):
        resolve_model_uri(uri)


def test_hub_uri_requires_filename(mocker: MockerFixture) -> None:
    uri = "hf://spaces/alice/policy@v1"
    resolve = mocker.patch(
        "huggingface_hub.HfFileSystem.resolve_path", return_value=SimpleNamespace(path_in_repo="")
    )
    download = mocker.patch("huggingface_hub.hf_hub_download")
    with pytest.raises(ValueError, match="filename"):
        resolve_model_uri(uri)
    resolve.assert_called_once_with(uri)
    download.assert_not_called()


def test_hub_uri_rejects_filesystem_root() -> None:
    with pytest.raises(ValueError, match="filename"):
        resolve_model_uri("hf://")
