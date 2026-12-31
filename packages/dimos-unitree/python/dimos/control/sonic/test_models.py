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


def test_installer_repairs_only_corrupt_assets_at_pinned_revisions(assets, monkeypatch, mocker):
    content = b"encoder"
    motion = b"pose,timestamp\n0,1\n"
    encoder = assets / "encoder.onnx"
    encoder.write_bytes(b"bad")
    monkeypatch.setitem(models.MODEL_FILES, "encoder.onnx", hashlib.sha256(content).hexdigest())
    monkeypatch.setattr(
        models, "MOTION_FILES", {"wave/joint_pos.csv": hashlib.sha256(motion).hexdigest()}
    )

    def fetch(*, local_dir, filename, **kwargs):
        (local_dir / filename).write_bytes(content)

    download = mocker.patch.object(models, "hf_hub_download", side_effect=fetch)
    request = mocker.patch.object(models.requests, "get")
    response = request.return_value.__enter__.return_value
    response.iter_content.return_value = [motion[:3], motion[3:]]
    paths = models.setup_models(assets)
    assert paths == [assets / "planner_sonic.onnx", encoder, assets / "motions/wave/joint_pos.csv"]
    assert paths[-1].read_bytes() == motion
    assert models.setup_models(assets) == paths
    assert models.setup_models(assets, check=True) == paths
    download.assert_called_once_with(
        repo_id=models.MODEL_REPOSITORY,
        revision=models.MODEL_REVISION,
        filename="encoder.onnx",
        local_dir=assets,
        force_download=True,
    )
    request.assert_called_once()
    assert models.MOTION_REVISION in request.call_args.args[0]
    response.raise_for_status.assert_called_once()


def test_failed_motion_verification_keeps_existing_file(tmp_path, mocker):
    path = tmp_path / "joint_pos.csv"
    path.write_bytes(b"original")
    request = mocker.patch.object(models.requests, "get")
    request.return_value.__enter__.return_value.iter_content.return_value = [b"partial"]
    with pytest.raises(ValueError, match="SHA-256 mismatch"):
        models._download_motion("wave/joint_pos.csv", path, hashlib.sha256(b"complete").hexdigest())
    assert path.read_bytes() == b"original"
    assert not path.with_suffix(".download").exists()


def test_check_cli_uses_model_directory_and_never_fetches_missing_files(
    assets, mocker, monkeypatch, capsys
):
    monkeypatch.setenv("SONIC_MODEL_DIR", str(assets))
    monkeypatch.setattr("sys.argv", ["dimos-sonic-models", "--check", "--planner-only"])
    download = mocker.patch.object(models, "hf_hub_download")
    models.main()
    assert f"Verified 1 SONIC assets in {assets}" in capsys.readouterr().out
    (assets / "planner_sonic.onnx").unlink()
    with pytest.raises(FileNotFoundError, match="planner_sonic.onnx"):
        models.main()
    download.assert_not_called()


@pytest.mark.parametrize("release", [35, 36])
def test_validate_matching_jetson_runtime(tmp_path, monkeypatch, release):
    from dimos.control.sonic import sonic_onnx_runtime as runtime

    marker = tmp_path / "nv_tegra_release"
    monkeypatch.setattr(runtime, "L4T_RELEASE", marker)
    monkeypatch.setattr(runtime.platform, "machine", lambda: "aarch64")
    assert runtime.jetson_l4t_major() is None
    marker.write_text(f"# R{release} (release), REVISION: 4.1")
    monkeypatch.setattr(runtime.ort, "__version__", runtime.JETSON_ORT_VERSIONS[release])
    runtime.validate_jetson_ort_version()
    monkeypatch.setattr(runtime.ort, "__version__", "0.0.0")
    with pytest.raises(RuntimeError, match="requires validated ONNX Runtime"):
        runtime.validate_jetson_ort_version()
    marker.write_text("# R34 (release)")
    with pytest.raises(RuntimeError, match="supports Jetson Linux"):
        runtime.validate_jetson_ort_version()


@pytest.mark.parametrize("failure", [False, True])
def test_preflight_cli_closes_the_pipeline_on_success_or_disagreement(
    tmp_path, monkeypatch, mocker, capsys, failure
):
    from dimos.control.sonic import preflight

    monkeypatch.setenv("SONIC_MODEL_DIR", str(tmp_path))
    setup = mocker.patch.object(preflight, "setup_models")
    pipeline = mocker.patch.object(preflight, "SonicPipeline").return_value
    verify = mocker.patch.object(preflight, "verify_planner", return_value=0.0)
    if failure:
        verify.side_effect = RuntimeError("discrepancy")
        with pytest.raises(RuntimeError, match="discrepancy"):
            preflight.main()
        assert "PASS" not in capsys.readouterr().out
    else:
        preflight.main()
        assert "PASS" in capsys.readouterr().out
    setup.assert_called_once_with(tmp_path, check=True, motions=False)
    verify.assert_called_once_with(pipeline, tmp_path / "planner_sonic.onnx")
    pipeline.close.assert_called_once()
