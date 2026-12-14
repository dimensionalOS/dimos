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

import json
from pathlib import Path

import pytest
from pytest_mock import MockerFixture

from dimos.autoresearch.artifact import digest
from dimos.control.holosoma import models
from dimos.robot.unitree.g1.tote_actions import SMALL_TOTE, ToteActions
from dimos.robot.unitree.g1.tote_artifact import (
    load_tote_candidate,
    open_tote_candidate,
    pack_tote_candidate,
    tote_contract,
)


def test_action_contract_names_the_simulation_inputs_and_geometry() -> None:
    contract = json.loads(tote_contract())
    assert "solved pad, robot and world contact forces" in contract["privileged_inputs"]
    for path in (
        "manipulation/grasping/rim.py",
        "manipulation/surfaces.py",
        "simulation/scenes/kitchen_living/table.py",
    ):
        assert len(contract["geometry_sources"][path]) == 64


@pytest.fixture
def artifact(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, mocker: MockerFixture
) -> tuple[Path, Path, Path]:
    # Model and distribution metadata here represent an installed wheel.
    # Editable refusal and source identity have separate artifact tests.
    mocker.patch(
        "dimos.autoresearch.artifact.distribution"
    ).return_value.read_text.return_value = None
    mocker.patch("dimos.autoresearch.artifact.installed_distributions", return_value=())
    mocker.patch("dimos.autoresearch.artifact.version", return_value="1.0")
    model = tmp_path / "model.onnx"
    model.write_bytes(b"asset fixture; inference is covered by native policy tests")
    manifest = tmp_path / "assets.json"
    manifest.write_text(
        json.dumps({"models": {"global_mocap": {"file": model.name, "sha256": digest(model)}}})
    )
    monkeypatch.setattr(models, "MANIFEST", manifest)
    original_path = models.model_path
    monkeypatch.setattr(
        models, "model_path", lambda variant, directory=tmp_path: original_path(variant, directory)
    )
    original_setup = models.setup_models
    monkeypatch.setattr(
        models,
        "setup_models",
        lambda directory=tmp_path, **kwargs: original_setup(directory, **kwargs),
    )
    source = tmp_path / "source.json"
    source.write_text(json.dumps({**json.loads(SMALL_TOTE.read_text()), "name": "portable"}))
    lockfile = tmp_path / "uv.lock"
    lockfile.write_text("version=1")
    bundle = tmp_path / "portable.zip"
    pack_tote_candidate(source, bundle, source_revision="a" * 40, lockfile=lockfile)
    return bundle, source, model


def test_archive_runs_without_source_or_installed_model(artifact: tuple[Path, Path, Path]) -> None:
    bundle, source, model = artifact
    source.unlink()
    model.unlink()
    with open_tote_candidate(bundle) as resolved:
        assert resolved.candidate.name == "portable"
        payload = resolved.model_directory / model.name
        assert payload.is_file()
    assert not payload.exists()


def test_live_actions_report_the_exact_archive_and_refuse_loose_config(
    artifact: tuple[Path, Path, Path],
) -> None:
    bundle, source, model = artifact
    actions = ToteActions(bundle, model.parent)
    assert actions.candidate.name == "portable"
    assert actions.digest == digest(bundle)
    with pytest.raises(ValueError, match="validated action bundle"):
        ToteActions(source, model.parent)


def test_live_binding_rejects_another_loaded_model(artifact: tuple[Path, Path, Path]) -> None:
    bundle, _, model = artifact
    model.write_bytes(b"different controller")
    with pytest.raises(ValueError, match="differs from the installed"):
        load_tote_candidate(bundle, model_directory=model.parent)


def test_runtime_source_change_invalidates_old_contract(
    artifact: tuple[Path, Path, Path], monkeypatch: pytest.MonkeyPatch
) -> None:
    bundle, _, _ = artifact
    monkeypatch.setattr(
        "dimos.robot.unitree.g1.tote_artifact.tote_contract", lambda: b"different semantics"
    )
    with pytest.raises(ValueError, match="contract differs"):
        with open_tote_candidate(bundle):
            pytest.fail("incompatible binding reached execution")
