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

import hashlib
import json

import pytest
import requests

from dimos.control.holosoma import models


@pytest.fixture
def checkpoint(tmp_path, monkeypatch):
    payload = b"pinned checkpoint"
    manifest = tmp_path / "assets.json"
    manifest.write_text(
        json.dumps(
            {
                "repository": "amazon-far/holosoma",
                "release": "holosoma-tracker-v1.0",
                "models": {
                    "local": {
                        "file": "holosoma_local.onnx",
                        "sha256": hashlib.sha256(payload).hexdigest(),
                    }
                },
            }
        )
    )
    monkeypatch.setattr(models, "MANIFEST", manifest)
    return tmp_path / "models", payload


def test_check_mode_never_downloads_or_writes(checkpoint, mocker):
    directory, payload = checkpoint
    download = mocker.patch.object(models.requests, "get")
    with pytest.raises(FileNotFoundError):
        models.setup_models(directory, variants=["local"], check=True)
    assert not directory.exists()
    directory.mkdir()
    path = models.model_path("local", directory)
    path.write_bytes(payload)
    models.setup_models(directory, variants=["local"], check=True)
    path.write_bytes(b"corrupt")
    with pytest.raises(ValueError, match="checksum mismatch"):
        models.setup_models(directory, variants=["local"], check=True)
    assert path.read_bytes() == b"corrupt"
    download.assert_not_called()


def test_verified_download_is_cached(checkpoint, mocker):
    directory, payload = checkpoint
    download = mocker.patch.object(models.requests, "get")
    response = download.return_value.__enter__.return_value
    response.iter_content.return_value = [payload[:7], payload[7:]]
    models.setup_models(directory, variants=["local"])
    models.setup_models(directory, variants=["local"])
    path = models.model_path("local", directory)
    assert path.read_bytes() == payload
    assert list(directory.iterdir()) == [path]
    download.assert_called_once_with(
        "https://github.com/amazon-far/holosoma/releases/download/"
        "holosoma-tracker-v1.0/holosoma_local.onnx",
        stream=True,
        timeout=(10, 120),
    )


@pytest.mark.parametrize("failure", ["checksum", "connection"])
def test_failed_download_preserves_previous_file_and_cleans_temporary(checkpoint, mocker, failure):
    directory, _ = checkpoint
    directory.mkdir()
    path = models.model_path("local", directory)
    path.write_bytes(b"previous file")
    download = mocker.patch.object(models.requests, "get")
    response = download.return_value.__enter__.return_value
    response.iter_content.return_value = [b"wrong checkpoint"]
    expected_error = ValueError
    if failure == "connection":
        response.iter_content.side_effect = requests.ConnectionError("interrupted")
        expected_error = requests.ConnectionError
    with pytest.raises(expected_error):
        models.setup_models(directory, variants=["local"])
    assert path.read_bytes() == b"previous file"
    assert list(directory.iterdir()) == [path]
