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

from contextlib import contextmanager
from hashlib import sha256

import httpx
import pytest

from dimos.utils.data import resolve_model_uri


def test_local_paths_and_integrity(tmp_path, monkeypatch):
    path = tmp_path / "test weights.onnx"
    path.write_bytes(b"actor")
    monkeypatch.setenv("HOME", str(tmp_path))
    digest = sha256(b"actor").hexdigest()
    for uri in (path, "~/test weights.onnx", path.as_uri()):
        assert resolve_model_uri(uri, sha256=digest.upper()) == path
    with pytest.raises(ValueError, match="digest mismatch"):
        resolve_model_uri(path, sha256="0" * 64)
    with pytest.raises(FileNotFoundError):
        resolve_model_uri(tmp_path / "missing")
    with pytest.raises(ValueError, match="Unsupported model URI"):
        resolve_model_uri("ftp://example.com/actor")


@pytest.mark.parametrize(
    "uri, repo_type, revision",
    [
        ("hf://alice/policy/weights/actor.onnx", "model", None),
        ("hf://models/alice/policy@v1/weights/actor.onnx", "model", "v1"),
        ("hf://datasets/alice/policy@v1/weights/actor.onnx", "dataset", "v1"),
        ("hf://spaces/alice/policy@v1/weights/actor.onnx", "space", "v1"),
        ("https://huggingface.co/alice/policy/resolve/v1/weights/actor.onnx", "model", "v1"),
        (
            "https://huggingface.co/datasets/alice/policy/resolve/v1/weights/actor.onnx",
            "dataset",
            "v1",
        ),
        ("https://huggingface.co/spaces/alice/policy/resolve/v1/weights/actor.onnx", "space", "v1"),
    ],
)
def test_hub_uri(uri, repo_type, revision, tmp_path, mocker):
    path = tmp_path / "actor.onnx"
    path.write_bytes(b"actor")
    download = mocker.patch("huggingface_hub.hf_hub_download", return_value=str(path))
    assert resolve_model_uri(uri, cache_dir=tmp_path) == path
    download.assert_called_once_with(
        repo_id="alice/policy",
        filename="weights/actor.onnx",
        repo_type=repo_type,
        revision=revision,
        cache_dir=tmp_path,
    )


@pytest.mark.parametrize("scheme", ["http", "https"])
def test_http_publishes_only_verified_stream_and_reuses_cache(tmp_path, monkeypatch, scheme):
    url = f"{scheme}://example.test/actor.onnx"
    cache = tmp_path / "cache"
    calls = []

    def serve(request: httpx.Request) -> httpx.Response:
        calls.append(request.url)
        assert not [p for p in cache.iterdir() if len(p.name) == 64]
        return httpx.Response(200, content=b"actor")

    @contextmanager
    def mock_stream(method, url, **kwargs):
        assert kwargs == {"follow_redirects": True, "timeout": 30.0}
        with (
            httpx.Client(transport=httpx.MockTransport(serve), **kwargs) as client,
            client.stream(method, url) as response,
        ):
            yield response

    monkeypatch.setattr(httpx, "stream", mock_stream)
    with pytest.raises(ValueError, match="digest mismatch"):
        resolve_model_uri(url, sha256="0" * 64, cache_dir=cache)
    assert list(cache.iterdir()) == []
    digest = sha256(b"actor").hexdigest()
    artifact = resolve_model_uri(url, sha256=digest, cache_dir=cache)
    assert artifact.read_bytes() == b"actor"
    assert resolve_model_uri(url, sha256=digest, cache_dir=cache) == artifact
    assert calls == [httpx.URL(url)] * 2
    artifact.write_bytes(b"modified")
    with pytest.raises(ValueError, match="digest mismatch"):
        resolve_model_uri(url, sha256=digest, cache_dir=cache)
