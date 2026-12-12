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

"""Independent trackers install only their pinned shared reference planner."""

import hashlib

import pytest

from dimos.control.sonic import models


@pytest.fixture
def assets(monkeypatch, tmp_path):
    content = b"test model fixture"
    monkeypatch.setattr(
        models,
        "MODEL_FILES",
        {
            "planner_sonic.onnx": hashlib.sha256(content).hexdigest(),
            "encoder.onnx": "not installed",
        },
    )
    (tmp_path / "planner_sonic.onnx").write_bytes(content)
    return tmp_path


def test_planner_only_check_needs_no_encoder_decoder_or_motion_assets(assets, mocker):
    download = mocker.patch.object(models, "hf_hub_download")
    motions = mocker.patch.object(models, "_download_motion")
    assert models.setup_models(assets, planner_only=True, check=True) == [
        assets / "planner_sonic.onnx"
    ]
    download.assert_not_called()
    motions.assert_not_called()


def test_planner_only_check_rejects_corruption_without_network(assets, mocker):
    (assets / "planner_sonic.onnx").write_bytes(b"corrupt")
    download = mocker.patch.object(models, "hf_hub_download")
    with pytest.raises(ValueError, match="SHA-256 mismatch"):
        models.setup_models(assets, planner_only=True, check=True)
    download.assert_not_called()
